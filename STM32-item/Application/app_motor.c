#include "app_motor.h"
#include "bsp_encoder.h"
#include "pid.h"
/* 本节用到 10ms 定时器句柄 */
extern TIM_HandleTypeDef htim1;

/* 10ms 速度 PID 任务：读编码器当周期脉冲 → 当当前速度 → 调速度 PID */
void pid_tick_speed(void)
{
    speedA_current = count_encoderA;
    speedB_current = count_encoderB;
    count_encoderA = 0;                 // 重置，得到下 10ms 的脉冲数
    count_encoderB = 0;

    speed_pid_control(speedA_target, speedB_target,
                      speedA_current, speedB_current);
}

/* 用函数指针中转一下，执行 pid_task 时，实际上执行了 pid_tick_speed 。
此处完全可以直接在中断里调用 pid_tick_speed()，但用函数指针可以在之后的章节中方便地切换到其他任务 */

static void (*pid_task)(void) = pid_tick_speed;

/* TIM1 更新中断回调：每 10ms 进一次，转给 pid_task 指向的任务 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        pid_task();                 // 速度(2.3) 或 位置(2.4/2.8) 任务
    }
}

/* 启动 10ms PID 定时中断（在各节 main 里调用一次） */
void start_pid_timer(void)
{
    HAL_TIM_Base_Start_IT(&htim1);
}

