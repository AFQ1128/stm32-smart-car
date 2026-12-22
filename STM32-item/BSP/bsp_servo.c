#include "bsp_servo.h"

#define SERVO_TIM_CH  TIM_CHANNEL_1    /* 舵机挂在 TIM4_CH1（PB6） */

/* 本节才用到舵机定时器句柄 → 才声明（句柄由 CubeMX 在 main.c 生成） */
extern TIM_HandleTypeDef htim4;

/* PWM 舵机：50Hz/20ms，通过改变高电平脉宽(µs)控制角度 */
void init_servo(void)
{
    HAL_TIM_PWM_Start(&htim4, SERVO_TIM_CH);
    __HAL_TIM_SET_COMPARE(&htim4, SERVO_TIM_CH, 1500);   // 初始中位 1500µs
}

/*
线性映射：把 x 从 [in_min, in_max] 映射到 [out_min, out_max]。
y = (x-in_min)*(out_max-out_min)/(in_max-in_min) + out_min
这里把角度索引(0~10)映射到脉宽(500~2100µs)。
*/
int32_t map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void update_servo_angle(uint8_t index)
{
    uint16_t pulse_width = (uint16_t)map(index, 0, 10, 500, 2400);
    __HAL_TIM_SET_COMPARE(&htim4, SERVO_TIM_CH, pulse_width);
}

