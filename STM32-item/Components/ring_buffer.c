#include "ring_buffer.h"

#define UART_RX_RING 32
static volatile uint8_t uart_rx_ring[UART_RX_RING];  /* 收到的字节环形缓冲 */
static volatile uint8_t uart_rx_head = 0;            /* 中断写入位置 */
static volatile uint8_t uart_rx_tail = 0;            /* 主循环读出位置 */

/* 收完一个字节的回调：存入环形缓冲，并立即重新挂起接收（等下一个字节） */
bool uart_rx_available(void)
{
    return uart_rx_tail != uart_rx_head;
}

uint8_t uart_rx_read(void)
{
    uint8_t c = uart_rx_ring[uart_rx_tail];
    uart_rx_tail = (uint8_t)((uart_rx_tail + 1) % UART_RX_RING);
    return c;
}

/* ---------- 双向环形缓冲区代码部分结束 ---------- */

void ring_buffer_push(uint8_t byte) {
 uint8_t next = (uint8_t)((uart_rx_head + 1) % UART_RX_RING);
 if(next != uart_rx_tail) { uart_rx_ring[uart_rx_head] = byte; uart_rx_head = next; }
}

