#ifndef PID_H
#define PID_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
extern volatile float outputA, outputB;
extern volatile int32_t speedA_target, speedB_target, speedA_current, speedB_current;
void speed_pid_control(int32_t,int32_t,int32_t,int32_t);
#endif
