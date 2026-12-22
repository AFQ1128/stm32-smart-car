#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
void init_motor(void);
void set_motor_speed(int motor_id, int speed);
void drive(int forward_speed, int turn_speed);
#endif
