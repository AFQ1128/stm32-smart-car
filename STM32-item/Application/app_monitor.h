#ifndef APP_MONITOR_H
#define APP_MONITOR_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
extern const int brightness_step;
void init_pwm_led(void);
bool check_button_pressed(void);
int update_breathing_led(bool);
void print(const char *fmt,...);
#endif
