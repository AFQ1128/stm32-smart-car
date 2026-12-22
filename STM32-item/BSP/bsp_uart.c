#include "bsp_uart.h"
#include "ring_buffer.h"
extern UART_HandleTypeDef huart1;
volatile uint8_t uart_rx_byte = 0;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        ring_buffer_push(uart_rx_byte);
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1);
    }
}

