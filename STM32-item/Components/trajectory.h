#ifndef TRAJECTORY_H
#define TRAJECTORY_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
extern volatile int32_t positionA_current, positionB_current, positionA_target, positionB_target;
void trapezoidal_plan(int32_t,int32_t,int32_t,int32_t,int32_t,int32_t);
void pid_tick_position(void);
void check_position_buttons(void);
#endif
