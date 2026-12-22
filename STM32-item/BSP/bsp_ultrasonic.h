#ifndef BSP_ULTRASONIC_H
#define BSP_ULTRASONIC_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
void time_init_dwt(void);
uint32_t micros(void);
void delay_us(uint32_t us);
void init_ultrasonic(void);
void trigger_ultrasonic(void);
double measure_distance(void);
#endif
