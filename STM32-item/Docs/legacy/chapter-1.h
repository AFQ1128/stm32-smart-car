#ifndef CHAPTER_1_H
#define CHAPTER_1_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart1;
extern const int brightness_step;
extern volatile uint8_t uart_rx_byte;
extern int16_t forward_speed, turn_speed;

void init_pwm_led(void);
bool check_button_pressed(void);
int update_breathing_led(bool breathing);
void print(const char *fmt, ...);
void init_motor(void);
void set_motor_speed(int motor_id, int speed);
void drive(int forward_speed, int turn_speed);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
bool uart_rx_available(void);
uint8_t uart_rx_read(void);
void uart_handler(void);

#endif
