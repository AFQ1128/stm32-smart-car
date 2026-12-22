#include "pid.h"
#include "bsp_motor.h"
#define KP 5.0f          // 比例增益
#define KI 0.1f           // 积分增益
#define KD 0.0f           // 微分增益
#define PID_OUT_MAX 1000.0f
#define PID_OUT_MIN -1000.0f

/*
限幅函数：clamp_f 把输出值限制在 [lo, hi] 范围内，
防止计算出的控制量超出电机可接受的范围（与第 1 章 drive 里的限幅同理）。
*/
static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

volatile float outputA = 0.0f, outputB = 0.0f;   // PID 计算出的电机 PWM 输出值
volatile int32_t speedA_target = 0, speedB_target = 0;     // 目标速度（编码器计数/10ms）
volatile int32_t speedA_current = 0, speedB_current = 0;   // 当前速度（编码器计数/10ms）

/*
反馈控制系统：根据“目标速度 - 当前速度”的误差，按 KP/KI/KD 算出输出，
驱动电机向目标速度收敛，形成闭环（区别于第 1 章的开环 drive）。
传入 motor_id 语义：A=左轮(motor0)、B=右轮(motor1)，与 set_motor_speed 一致。
*/
void speed_pid_control(int32_t speedA_target_in, int32_t speedB_target_in,
                       int32_t speedA_cur, int32_t speedB_cur)
{
    float errorA = (float)(speedA_target_in - speedA_cur);
    float errorB = (float)(speedB_target_in - speedB_cur);

    static float integralA = 0, integralB = 0;
    static float last_errorA = 0, last_errorB = 0;

    integralA += errorA;
    integralB += errorB;

    float derivativeA = errorA - last_errorA;
    float derivativeB = errorB - last_errorB;

    outputA = KP * errorA + KI * integralA + KD * derivativeA;
    outputB = KP * errorB + KI * integralB + KD * derivativeB;

    /*
    积分抗饱和：当 PID 输出达到限幅值时，撤销本次积分累加，
    防止积分项在饱和状态下持续增长导致恢复延迟（积分饱和现象）。
    */
    if (outputA <= PID_OUT_MIN || outputA >= PID_OUT_MAX)
        integralA -= errorA;
    if (outputB <= PID_OUT_MIN || outputB >= PID_OUT_MAX)
        integralB -= errorB;

    outputA = clamp_f(outputA, PID_OUT_MIN, PID_OUT_MAX);
    outputB = clamp_f(outputB, PID_OUT_MIN, PID_OUT_MAX);

    /* 输出范围 ±1000 与第 1 章 set_motor_speed 的 PWM 占空比范围一致 */
    set_motor_speed(0, (int)outputA);   // 左轮（电机A）
    set_motor_speed(1, (int)outputB);   // 右轮（电机B）

    last_errorA = errorA;
    last_errorB = errorB;
}

