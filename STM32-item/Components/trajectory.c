#include "trajectory.h"
#include <math.h>
#include "pid.h"
#include "bsp_encoder.h"
#include "protocol.h"
volatile int32_t positionA_current = 0, positionB_current = 0;   // 当前位置（累计脉冲）
volatile int32_t positionA_target = 0, positionB_target = 0;     // 目标位置（脉冲）

#define TRAP_ACCEL 0.2f      // 加速度（脉冲/10ms²）若仍震荡可调小 PID 参数
#define TRAP_SPEED_MAX 30    // 最高速度（脉冲/10ms）
#define POS_THRESHOLD 40     // 到达判定：位置误差小于此值视为接近目标
#define SPEED_THRESHOLD 10   // 到达判定：速度小于此值视为已停下

/*
梯形速度规划器：根据目标位置与当前位置，按恒定加速度加速/减速，
计算出“命令速度”，保证精确停在目标点；A、B 两轮独立计算。
到达判定：位置误差与速度同时小于阈值 → 目标速度归 0。
*/
void trapezoidal_plan(int32_t posA_target, int32_t posB_target,
                      int32_t posA_cur, int32_t posB_cur,
                      int32_t speedA_cur, int32_t speedB_cur)
{
    int32_t errA = posA_target - posA_cur;
    int32_t errB = posB_target - posB_cur;

    /* 用三目运算符计算误差绝对值（到目标还有多远） */
    int32_t distA = (errA < 0 ? -errA : errA);
    int32_t distB = (errB < 0 ? -errB : errB);

    if (distA < POS_THRESHOLD && distB < POS_THRESHOLD &&
        (speedA_cur < 0 ? -speedA_cur : speedA_cur) < SPEED_THRESHOLD &&
        (speedB_cur < 0 ? -speedB_cur : speedB_cur) < SPEED_THRESHOLD)
    {
        speedA_target = 0;
        speedB_target = 0;
        return;
    }

    /* ============ 电机 A ============ */
    static float cmdA = 0;
    {
        float dir = (errA >= 0) ? 1.0f : -1.0f;            // 方向：目标在前为正
        float abs_cmd = (cmdA < 0 ? -cmdA : cmdA);         // 当前命令速度绝对值
        float decel_dist = abs_cmd * abs_cmd / (2.0f * TRAP_ACCEL);   // 减速所需距离
        if (distA <= decel_dist)
            abs_cmd = sqrtf((float)distA * 2.0f * TRAP_ACCEL);        // 进入减速段
        else
        {
            abs_cmd += TRAP_ACCEL;                        // 加速/匀速段
            if (abs_cmd > TRAP_SPEED_MAX) abs_cmd = TRAP_SPEED_MAX;   // 限最高速
        }
        cmdA = dir * abs_cmd;
        speedA_target = (int32_t)cmdA;
    }

    /* ============ 电机 B ============ */
    static float cmdB = 0;
    {
        float dir = (errB >= 0) ? 1.0f : -1.0f;
        float abs_cmd = (cmdB < 0 ? -cmdB : cmdB);
        float decel_dist = abs_cmd * abs_cmd / (2.0f * TRAP_ACCEL);
        if (distB <= decel_dist)
            abs_cmd = sqrtf((float)distB * 2.0f * TRAP_ACCEL);
        else
        {
            abs_cmd += TRAP_ACCEL;
            if (abs_cmd > TRAP_SPEED_MAX) abs_cmd = TRAP_SPEED_MAX;
        }
        cmdB = dir * abs_cmd;
        speedB_target = (int32_t)cmdB;
    }

    speed_pid_control(speedA_target, speedB_target, speedA_cur, speedB_cur);
}

/* 位置 PID 定时任务：每 10ms 累加编码器脉冲得到当前位置，再梯形规划 */
void pid_tick_position(void)
{
    int32_t sA = count_encoderA;
    int32_t sB = -count_encoderB;

    /*
    位置累加：把本次周期的脉冲数累加进位置变量，即“对速度积分”，
    从而得到电机的绝对位置（脉冲）。
    */
    positionA_current += sA;
    positionB_current += sB;
    count_encoderA = 0;
    count_encoderB = 0;

    trapezoidal_plan(positionA_target, positionB_target,
                     positionA_current, positionB_current,
                     sA, sB);
}

/* 位置脉冲指令：检测控制字节 bit2/bit3 上升沿，触发前进/后退 5000 脉冲 */
void check_position_buttons(void)
{
    static bool last_fwd = false, last_bwd = false;

    if (control_fwd_pulse && !last_fwd)      // bit2 上升沿 → 前进
    {
        positionA_target += 5000;
        positionB_target += 5000;
    }
    last_fwd = control_fwd_pulse;

    if (control_bwd_pulse && !last_bwd)      // bit3 上升沿 → 后退
    {
        positionA_target -= 5000;
        positionB_target -= 5000;
    }
    last_bwd = control_bwd_pulse;
}

