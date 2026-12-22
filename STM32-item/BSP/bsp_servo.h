#ifndef BSP_SERVO_H
#define BSP_SERVO_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
void init_servo(void);
int32_t map(int32_t,int32_t,int32_t,int32_t,int32_t);
void update_servo_angle(uint8_t index);
#endif
