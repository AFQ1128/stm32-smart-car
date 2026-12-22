#ifndef PROTOCOL_H
#define PROTOCOL_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
extern int16_t forward_speed, turn_speed;
extern volatile bool control_switch, control_mode, control_fwd_pulse, control_bwd_pulse;
extern volatile int16_t forward_target, turn_target;
void uart_handler(void);
void uart_handler_control(void);
#endif
