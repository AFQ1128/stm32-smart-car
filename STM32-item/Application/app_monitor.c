#include "app_monitor.h"
#define BUTTON_PORT GPIOA
#define BUTTON_PIN GPIO_PIN_0

extern TIM_HandleTypeDef htim2;

/*
const变量：在函数内定义的 const 变量在程序周期内值不可修改，且只初始化一次。适用于常量值的定义。
全局变量：在函数外部定义的变量，在整个程序中都可以访问和修改。
*/
const int brightness_step = 10;                    // 亮度变化步长

void init_pwm_led(void)
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);      // 启动 TIM2_CH2 的 PWM 输出（PA1）
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);   // 初始占空比为 0（LED 关闭）
}

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "usbd_cdc_if.h"   /* USB 虚拟串口(CDC)：本节打印用它发给电脑，故在本节引入 */

/*
函数返回值：
函数可以返回一个值，表示函数执行的结果或状态。
check_button_pressed 函数用于检测按钮是否被按下，并返回一个布尔值表示按钮状态。
*/
bool check_button_pressed(void)
{
    static bool last_button_state = true;             // 记录上一次按钮的状态，初始为未按下（高电平）
    bool cur = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_SET);  // 读取当前按钮状态

    if (last_button_state && !cur)
    {
        last_button_state = cur;                      // 更新 last_button_state
        return true;                                  // 检测到按钮按下，返回 true
    }

    last_button_state = cur;                          // 更新 last_button_state
    return false;                                     // 没有检测到按钮按下，返回 false
}

/*
函数传入参数：
函数可以接受参数，这些参数在函数内部使用来执行特定的操作。
update_breathing_led 函数接受一个布尔参数 breathing，表示当前是否处于呼吸模式，根据该参数来更新 LED 的状态。
*/
int update_breathing_led(bool breathing)
{
    if (!breathing)
    {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);   // 关闭 LED
        return -1;                                         // 用 -1 表示“当前未在呼吸”
    }
    else
    {
        static int brightness = 0;                    // 记录当前亮度
        static bool direction = true;                 // 记录亮度变化方向

        if (direction)
        {
            brightness += brightness_step;            // 增加亮度
            if (brightness >= 1000)
            {                                          // 达到最大亮度
                brightness = 1000;
                direction = false;                     // 切换为减少亮度
            }
        }
        else
        {
            brightness -= brightness_step;            // 减少亮度
            if (brightness <= 0)
            {                                          // 达到最小亮度
                brightness = 0;
                direction = true;                      // 切换为增加亮度
            }
        }
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, brightness);   // 设置 PWM 占空比以调整 LED 亮度
        return brightness;                             // 返回当前亮度值
    }
}

void print(const char *fmt, ...)
{
    char buf[64];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);                // 先把格式化结果写入 buf
    va_end(args);
    CDC_Transmit_FS((uint8_t *)buf, (uint16_t)strlen(buf)); // 通过 USB 虚拟串口发给电脑
}

/*
引脚资源分配：单片机的引脚支持不同的功能，因此要合理分配引脚资源，避免冲突。
这里两个电机的 4 个方向脚（PB12~PB15，输出）与 2 路 PWM（PA6/PA7 = TIM3_CH1/CH2）
已在 CubeMX 里分配好，引脚宏 IN1_A_Pin/IN2_A_Pin/IN1_B_Pin/IN2_B_Pin 由 main.h 生成。
*/
/* 本节才用到电机定时器句柄 → 才声明 */
extern TIM_HandleTypeDef htim3;

