#include "host_uart.h"
#include "bsp_debug_usart.h"
#include "stm32f4xx_dma.h"
#include <string.h>

/* F407 USART3: DMA1 channel 4, RX stream 1, TX stream 3. */
#define RX_SIZE 4096U
#define TX_SIZE 1024U
#define RX_ERRORS (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1)
#define RX_CLEAR (RX_ERRORS | DMA_LISR_TCIF1 | DMA_LISR_HTIF1 | DMA_LISR_FEIF1)
#define TX_ERRORS (DMA_LISR_TEIF3 | DMA_LISR_DMEIF3)
#define TX_CLEAR (TX_ERRORS | DMA_LISR_TCIF3 | DMA_LISR_HTIF3 | DMA_LISR_FEIF3)
#define UART_ERRORS (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)

static volatile uint8_t rx[RX_SIZE];
static uint8_t tx[TX_SIZE];
static volatile uint32_t wraps;
static uint32_t consumed, head, tail, active;
volatile uint32_t host_rx_overruns, host_rx_errors, host_tx_errors;

void DMA1_Stream1_IRQHandler(void)
{
    if (DMA1->LISR & DMA_LISR_TCIF1) {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1;
        ++wraps;
        __DSB();
    }
}

static void start_rx(void)
{
    wraps = consumed = 0;
    DMA1->LIFCR = RX_CLEAR;
    DMA1_Stream1->M0AR = (uint32_t)rx;
    DMA1_Stream1->NDTR = RX_SIZE;
    DMA1_Stream1->CR |= DMA_SxCR_EN;
}

void HostUart_Init(void)
{
    DMA_InitTypeDef d;
    External_USART3_Config();
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);
    DMA_DeInit(DMA1_Stream1);
    DMA_DeInit(DMA1_Stream3);
    DMA_StructInit(&d);
    d.DMA_Channel = DMA_Channel_4;
    d.DMA_PeripheralBaseAddr = (uint32_t)&USART3->DR;
    d.DMA_MemoryInc = DMA_MemoryInc_Enable;
    d.DMA_Memory0BaseAddr = (uint32_t)rx;
    d.DMA_BufferSize = RX_SIZE;
    d.DMA_Mode = DMA_Mode_Circular;
    d.DMA_Priority = DMA_Priority_High;
    DMA_Init(DMA1_Stream1, &d);
    DMA_ITConfig(DMA1_Stream1, DMA_IT_TC, ENABLE);
    NVIC_ClearPendingIRQ(DMA1_Stream1_IRQn);
    NVIC_SetPriority(DMA1_Stream1_IRQn, 14U);
    NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    start_rx();

    d.DMA_Memory0BaseAddr = (uint32_t)tx;
    d.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    d.DMA_Mode = DMA_Mode_Normal;
    d.DMA_BufferSize = 1;
    d.DMA_Priority = DMA_Priority_Low;
    DMA_Init(DMA1_Stream3, &d);
    DMA1->LIFCR = TX_CLEAR;
    USART_DMACmd(USART3, USART_DMAReq_Rx | USART_DMAReq_Tx, ENABLE);
}

/* If an interrupt straddled NDTR, defer until the next poll. */
static int produced(uint32_t *value)
{
    uint32_t w = wraps;
    uint32_t left = DMA1_Stream1->NDTR;
    if ((DMA1->LISR & DMA_LISR_TCIF1) || wraps != w) return 0;
    *value = w * RX_SIZE + (RX_SIZE - left);
    return 1;
}

int HostUart_Read(uint8_t *dst, unsigned capacity)
{
    uint32_t end, n, i;
    if ((USART3->SR & UART_ERRORS) || (DMA1->LISR & RX_ERRORS) ||
        !(DMA1_Stream1->CR & DMA_SxCR_EN)) {
        (void)USART3->DR;
        ++host_rx_errors;
        if (!(DMA1_Stream1->CR & DMA_SxCR_EN)) start_rx();
        else {
            DMA1->LIFCR = RX_ERRORS;
            if (produced(&end)) consumed = end;
        }
        return -1;
    }
    if (!produced(&end)) return 0;
    n = end - consumed;
    if (n > capacity) n = capacity;
    if (!n) return 0;
    for (i=0; i<n; ++i) dst[i] = rx[(consumed+i) & (RX_SIZE-1U)];
    if (!produced(&end)) return 0;
    if (end - consumed > RX_SIZE) {
        ++host_rx_overruns;
        consumed = end;
        return -1;
    }
    consumed += n;
    return (int)n;
}

void HostUart_Poll(void)
{
    uint32_t offset, flags;
    if (DMA1_Stream3->CR & DMA_SxCR_EN) return;
    if (active) {
        flags = DMA1->LISR;
        if (!(flags & (DMA_LISR_TCIF3 | TX_ERRORS))) return;
        if (flags & TX_ERRORS) {
            ++host_tx_errors;
            tail = head; /* Drop the rest of any partial frame. */
        } else tail += active;
        active = 0;
        DMA1->LIFCR = TX_CLEAR;
    }
    if (head == tail) return;
    offset = tail & (TX_SIZE-1U);
    active = head - tail;
    if (active > TX_SIZE-offset) active = TX_SIZE-offset;
    DMA1_Stream3->M0AR = (uint32_t)&tx[offset];
    DMA1_Stream3->NDTR = active;
    __DMB();
    DMA1_Stream3->CR |= DMA_SxCR_EN;
}

/* TX head, tail and active are exclusively foreground-owned. */
unsigned HostUart_TxFree(void)
{
    return TX_SIZE - (head - tail);
}

/* Queue the entire frame or reject it. Never overwrite an active transfer. */
int HostUart_Send(const uint8_t *src, unsigned length)
{
    uint32_t pos = head & (TX_SIZE-1U);
    uint32_t first = TX_SIZE-pos;
    if (!length || length > HostUart_TxFree()) return 0;
    if (first > length) first = length;
    memcpy(tx+pos, src, first);
    if (first < length) memcpy(tx, src+first, length-first);
    head += length;
    HostUart_Poll();
    return 1;
}
