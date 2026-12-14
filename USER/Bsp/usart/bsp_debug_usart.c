//############################################################
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//版权所有，盗版必究
//EtherCAT从站学习板
//Author：廷华电子设计
//淘宝店铺: https://shop461235811.taobao.com/
//我的博客：https://blog.csdn.net/zhandouhu/article/category/9455918
//############################################################

  
#include "./Bsp/usart/bsp_debug_usart.h"

#include "stm32f4xx_dma.h"

#define TX_SIZE 2048U
#define TX_MASK (TX_SIZE - 1U)
#define TX_CLEAR (DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7)

static uint8_t tx_buf[TX_SIZE];
static volatile uint16_t tx_head, tx_tail, tx_len;
static volatile uint8_t tx_online;
volatile uint32_t usart1_tx_dropped;
volatile uint32_t usart1_dma_errors;

/* Call once, before the first printf. */
static void Debug_TX_Init(void)
{
    DMA_InitTypeDef d;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);
    DMA_DeInit(DMA2_Stream7);
    DMA_StructInit(&d);
    d.DMA_Channel = DMA_Channel_4;
    d.DMA_PeripheralBaseAddr = (uint32_t)&DEBUG_USART->DR;
    d.DMA_Memory0BaseAddr = (uint32_t)tx_buf;
    d.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    d.DMA_MemoryInc = DMA_MemoryInc_Enable;
    d.DMA_BufferSize = 1;
    d.DMA_Mode = DMA_Mode_Normal;
    DMA_Init(DMA2_Stream7, &d);

    DMA2->HIFCR = TX_CLEAR;
    DMA_ITConfig(DMA2_Stream7, DMA_IT_TC | DMA_IT_TE | DMA_IT_DME, ENABLE);
    NVIC_ClearPendingIRQ(DMA2_Stream7_IRQn);
    NVIC_SetPriority(DMA2_Stream7_IRQn, 15U);
    NVIC_EnableIRQ(DMA2_Stream7_IRQn);
    USART_DMACmd(DEBUG_USART, USART_DMAReq_Tx, ENABLE);
    tx_online = 1;
}

/* Start only the contiguous region before the ring wraps. */
static void Debug_TX_Start(void)
{
    uint16_t head = tx_head;
    uint16_t tail = tx_tail;

    if (!tx_online || tx_len || head == tail)
        return;

    tx_len = (uint16_t)((head > tail) ? (head - tail) : (TX_SIZE - tail));
    DMA2_Stream7->M0AR = (uint32_t)&tx_buf[tail];
    DMA2_Stream7->NDTR = tx_len;
    __DMB();
    DMA2_Stream7->CR |= DMA_SxCR_EN;
}

void DMA2_Stream7_IRQHandler(void)
{
    uint32_t flags = DMA2->HISR;
    DMA2->HIFCR = TX_CLEAR;

    if (flags & (DMA_HISR_TEIF7 | DMA_HISR_DMEIF7))
    {
        tx_online = 0;
        usart1_dma_errors++;
        USART_DMACmd(DEBUG_USART, USART_DMAReq_Tx, DISABLE);
        DMA2_Stream7->CR &= ~DMA_SxCR_EN;
        return;
    }

    if (flags & DMA_HISR_TCIF7)
    {
        tx_tail = (uint16_t)((tx_tail + tx_len) & TX_MASK);
        tx_len = 0;
        Debug_TX_Start();
    }
}

 /**
  * @brief  USART1 GPIO 配置,工作模式配置。115200 8-N-1
  * @param  无
  * @retval 无
  */
void Debug_USART_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
		
  RCC_AHB1PeriphClockCmd( DEBUG_USART_RX_GPIO_CLK|DEBUG_USART_TX_GPIO_CLK, ENABLE);

  /* Enable UART clock */
  RCC_APB2PeriphClockCmd(DEBUG_USART_CLK, ENABLE);
  
  /* Connect PXx to USARTx_Tx*/
  GPIO_PinAFConfig(DEBUG_USART_RX_GPIO_PORT,DEBUG_USART_RX_SOURCE, DEBUG_USART_RX_AF);

  /* Connect PXx to USARTx_Rx*/
  GPIO_PinAFConfig(DEBUG_USART_TX_GPIO_PORT,DEBUG_USART_TX_SOURCE,DEBUG_USART_TX_AF);

  /* Configure USART Tx as alternate function  */
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;

  GPIO_InitStructure.GPIO_Pin = DEBUG_USART_TX_PIN  ;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(DEBUG_USART_TX_GPIO_PORT, &GPIO_InitStructure);

  /* Configure USART Rx as alternate function  */
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Pin = DEBUG_USART_RX_PIN;
  GPIO_Init(DEBUG_USART_RX_GPIO_PORT, &GPIO_InitStructure);
			
  /* USART1 mode config */
  USART_InitStructure.USART_BaudRate = DEBUG_USART_BAUDRATE;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits = USART_StopBits_1;
  USART_InitStructure.USART_Parity = USART_Parity_No ;
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
  USART_Init(DEBUG_USART, &USART_InitStructure); 
  USART_Cmd(DEBUG_USART, ENABLE);
	
	USART_ClearFlag(DEBUG_USART, USART_FLAG_TC);
    Debug_TX_Init();
}

/* P3 connector: PD8 is TX and PD9 is RX. */
void External_USART3_Config(void)
{
  GPIO_InitTypeDef gpio;
  USART_InitTypeDef usart;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

  GPIO_PinAFConfig(GPIOD, GPIO_PinSource8, GPIO_AF_USART3);
  GPIO_PinAFConfig(GPIOD, GPIO_PinSource9, GPIO_AF_USART3);
  gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
  gpio.GPIO_Mode = GPIO_Mode_AF;
  gpio.GPIO_Speed = GPIO_Speed_50MHz;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOD, &gpio);

  USART_StructInit(&usart);
  usart.USART_BaudRate = 2000000U;
  usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
  USART_Init(USART3, &usart);
  USART_Cmd(USART3, ENABLE);
}

/* Send a NUL-terminated string on USART3 without using the printf stream. */
void External_USART3_Write(const char *text)
{
  while (*text != '\0')
  {
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART3, (uint8_t)*text++);
  }
}

///重定向c库函数printf到USART1
int fputc(int ch, FILE *f)
{
    uint32_t mask = __get_PRIMASK();
    uint16_t next;
    (void)f;

    __disable_irq();
    next = (uint16_t)((tx_head + 1U) & TX_MASK);
    if (!tx_online || next == tx_tail)
    {
        usart1_tx_dropped++;
    }
    else
    {
        tx_buf[tx_head] = (uint8_t)ch;
        tx_head = next;
        Debug_TX_Start();
    }
    __set_PRIMASK(mask);
    return (unsigned char)ch;
}

///重定向c库函数scanf到USART1
int fgetc(FILE *f)
{
		/* 等待串口1输入数据 */
		while (USART_GetFlagStatus(DEBUG_USART, USART_FLAG_RXNE) == RESET);

		return (int)USART_ReceiveData(DEBUG_USART);
}
/*********************************************END OF FILE**********************/
