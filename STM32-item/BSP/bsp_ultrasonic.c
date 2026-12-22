#include "bsp_ultrasonic.h"

/* 引脚宏来自 CubeMX 的 User Label（在 main.h 中自动生成），这里不再手写 */
/* 引用：ULTRASONIC_TRIG_Pin/_GPIO_Port = PB7、ULTRASONIC_ECHO_Pin/_GPIO_Port = PB8 */

/* 微秒级计时：STM32 的 HAL 只提供毫秒 HAL_GetTick()，测距需要 µs 精度，
   所以启用内核 DWT 计数器（72MHz，每计数 ≈ 1/72 µs）做微秒计时。 */
void time_init_dwt(void)
{
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk))
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   // 使能 DWT 访问
        DWT->CYCCNT = 0;
        DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;             // 启动周期计数
    }
}

/* 返回开机以来的微秒数（µs） */
uint32_t micros(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

/* 微秒级阻塞延时（delay_us） */
void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) { /* 等待 */ }
}

void init_ultrasonic(void)
{
    time_init_dwt();   // 初始化 µs 计时（TRIG/ECHO 引脚模式已由 CubeMX 配好）
}

void trigger_ultrasonic(void)
{
    /* 给 TRIG 一个 ≥10µs 的高电平脉冲，HC-SR04 便会自动发 8 个 40kHz 声波 */
    HAL_GPIO_WritePin(ULTRASONIC_TRIG_GPIO_Port, ULTRASONIC_TRIG_Pin, GPIO_PIN_RESET);
    delay_us(2);
    HAL_GPIO_WritePin(ULTRASONIC_TRIG_GPIO_Port, ULTRASONIC_TRIG_Pin, GPIO_PIN_SET);
    delay_us(12);
    HAL_GPIO_WritePin(ULTRASONIC_TRIG_GPIO_Port, ULTRASONIC_TRIG_Pin, GPIO_PIN_RESET);
}

/* 测量距离：量 ECHO 高电平脉宽 → 距离 = 脉宽µs / 58.2 (cm)
   阻塞式测量：函数会等待回声返回，期间主循环被阻塞（可能影响系统响应）。 */
double measure_distance(void)
{
    const uint32_t timeout_us = 10000;   // 10ms 超时

    trigger_ultrasonic();

    /* 等待 ECHO 变高（超时则返回 -1 表示测量失败） */
    uint32_t t0 = micros();
    while (HAL_GPIO_ReadPin(ULTRASONIC_ECHO_GPIO_Port, ULTRASONIC_ECHO_Pin) == GPIO_PIN_RESET)
    {
        if (micros() - t0 > timeout_us) return -1.0;
    }

    uint32_t start = micros();           // 记录回声开始
    while (HAL_GPIO_ReadPin(ULTRASONIC_ECHO_GPIO_Port, ULTRASONIC_ECHO_Pin) == GPIO_PIN_SET)
    {
        if (micros() - start > timeout_us) return -1.0;
    }
    uint32_t duration = micros() - start;   // 回声脉宽 µs

    return (double)duration / 58.2;         // ≈ cm
}

