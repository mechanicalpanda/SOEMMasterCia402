#ifndef HOST_UART_H
#define HOST_UART_H
#include <stdint.h>

/* All calls except the DMA interrupt belong to the main loop. */
void HostUart_Init(void);
void HostUart_Poll(void);
int HostUart_Read(uint8_t *dst, unsigned capacity); /* -1: lost data */
unsigned HostUart_TxFree(void);
int HostUart_Send(const uint8_t *src, unsigned length);
extern volatile uint32_t host_rx_overruns, host_rx_errors, host_tx_errors;
#endif
