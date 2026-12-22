#ifndef RING_BUFFER_H
#define RING_BUFFER_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
bool uart_rx_available(void);
uint8_t uart_rx_read(void);
void ring_buffer_push(uint8_t byte);
#endif
