#include "app_control.h"
#include "pid.h"
#include "bsp_servo.h"
#include "bsp_ultrasonic.h"
static const int AUTO_DRIVE_FORWARD_SPEED = 30;  // 前进速度（编码器计数/10ms）
static const int AUTO_DRIVE_TURN_SPEED   = 15;   // 转向速度
static const double EMERGENCY_CM = 15.0;         // 紧急刹车距离(cm)
static const int SERVO_WAIT_MS   = 100;          // 舵机到位等待时间(ms)
static const int BACKUP_MS       = 500;          // 后退持续时间(ms)
static const int TURN_MS         = 300;          // 自转持续时间(ms)
static const double CENTER_INDEX = 5.0;          // 7 通道中间值(2~8 中间)
static const double DEVIATION_GAIN = 9.0;        // 偏差 → 速度增益
static const double SAFE_DIST     = 200.0;       // 超时/失败时替代距离(cm)

/*
枚举状态机：自动驾驶的四个状态：
- FORWARD   前进中，交替扫描 7 个通道，重心法微调方向
- BACKUP    遇障后退，倒计时结束进入全向扫描
- SCAN_FULL 全向扫描 11 个通道，比较左右决定转向
- TURN      原地自转，结束后重新前进
*/
static enum {
    FORWARD,
    BACKUP,
    SCAN_FULL,
    TURN
} drive_state = FORWARD;

static uint8_t fwd_scan_i = 0;             // 当前扫描的缓冲索引(0~6)
static bool fwd_scan_toward_right = true;  // true=左→右, false=右→左
static double fwd_buf[7] = {0};            // 7 个通道距离缓存
static uint8_t fwd_count = 0;              // 本轮已扫通道数
static uint32_t fwd_servo_time = 0;        // 舵机等待计时(ms)
static uint32_t backup_timer = 0;          // 后退计时
static uint8_t scan_index = 0;             // 当前扫描通道(0~10)
static double scan_buffer[11] = {0};       // 11 通道距离缓存
static uint32_t scan_servo_time = 0;       // 舵机等待计时
static int turn_direction = 0;             // -1 左转, 1 右转
static uint32_t turn_timer = 0;            // 自转计时

static double safe_dist(double d)
{
    return (d < 0) ? SAFE_DIST : d;   // 测量失败(-1)时用较远距离替代
}

void auto_drive_logic(void)
{
    switch (drive_state)
    {
    case FORWARD:
    {
        uint8_t idx = 2 + fwd_scan_i;   // 用舵机 2~8 号位置当 7 通道

        /*
        非阻塞延时：用 HAL_GetTick() 时间戳代替 delay 阻塞等待。
        等舵机稳定期间主循环仍可继续处理其它任务（PID 由定时中断在跑）。
        */
        if (fwd_servo_time == 0)
        {
            update_servo_angle(idx);
            fwd_servo_time = HAL_GetTick();
            break;
        }
        if (HAL_GetTick() - fwd_servo_time < SERVO_WAIT_MS)
            break;
        fwd_servo_time = 0;

        fwd_buf[fwd_scan_i] = safe_dist(measure_distance());
        if (fwd_count < 7) fwd_count++;

        if (fwd_buf[fwd_scan_i] < EMERGENCY_CM && fwd_buf[fwd_scan_i] > 1.0)
        {
            drive_state = BACKUP;
            backup_timer = HAL_GetTick();
            speedA_target = -AUTO_DRIVE_FORWARD_SPEED;
            speedB_target = -AUTO_DRIVE_FORWARD_SPEED;
            fwd_count = 0;
            fwd_servo_time = 0;
            update_servo_angle(0);
            break;
        }

        /*
        重心加权计算：以各通道距离为权重算加权中心，与正中间比较得到偏差。
        偏差指向“障碍较远”的一侧 → 用偏差微调差速转向，远离障碍。
        */
        double total_weight = 0, weighted_sum = 0;
        for (uint8_t i = 0; i < 7; i++)
        {
            weighted_sum += (2 + i) * fwd_buf[i];
            total_weight += fwd_buf[i];
        }
        float deviation = (float)(weighted_sum / total_weight) - (float)CENTER_INDEX;
        speedA_target = AUTO_DRIVE_FORWARD_SPEED + (int)(-deviation * DEVIATION_GAIN);
        speedB_target = AUTO_DRIVE_FORWARD_SPEED - (int)(-deviation * DEVIATION_GAIN);

        /*
        折返扫描：扫描指针在 0~6 来回移动，让舵机平滑摆动，
        避免每次从头扫造成的机械冲击与测量延迟。
        */
        if (fwd_scan_toward_right)
        {
            fwd_scan_i++;
            if (fwd_scan_i >= 7)
            {
                fwd_scan_toward_right = false;
                fwd_scan_i = 6;
                fwd_count = 0;
            }
        }
        else
        {
            if (fwd_scan_i == 0)
            {
                fwd_scan_toward_right = true;
                fwd_count = 0;
            }
            else
                fwd_scan_i--;
        }
        break;
    }
    case BACKUP:
    {
        if (HAL_GetTick() - backup_timer >= BACKUP_MS)
        {
            drive_state = SCAN_FULL;
            scan_index = 0;
            scan_servo_time = 0;
            speedA_target = 0;
            speedB_target = 0;
        }
        break;
    }
    case SCAN_FULL:
    {
        if (scan_servo_time == 0)
        {
            update_servo_angle(scan_index);
            scan_servo_time = HAL_GetTick();
            break;
        }
        if (HAL_GetTick() - scan_servo_time < SERVO_WAIT_MS)
            break;
        scan_servo_time = 0;

        scan_buffer[scan_index] = safe_dist(measure_distance());
        scan_index++;
        if (scan_index < 11)
            break;
        scan_index = 0;

        double left_avg = 0, right_avg = 0;
        for (int i = 0; i <= 4; i++)  right_avg += scan_buffer[i];
        for (int i = 6; i <= 10; i++) left_avg  += scan_buffer[i];
        left_avg  /= 5.0;
        right_avg /= 5.0;
        if (left_avg < right_avg)
            turn_direction = 1;      // 左边更堵 → 右转
        else
            turn_direction = -1;     // 右边更堵 → 左转

        drive_state = TURN;
        speedA_target =  turn_direction * AUTO_DRIVE_TURN_SPEED;
        speedB_target = -turn_direction * AUTO_DRIVE_TURN_SPEED;
        break;
    }
    case TURN:
    {
        if (turn_timer == 0)
            turn_timer = HAL_GetTick();
        if (HAL_GetTick() - turn_timer >= TURN_MS)
        {
            turn_timer = 0;
            drive_state = FORWARD;
            scan_index = 0;
            scan_servo_time = 0;
        }
        break;
    }
    }
}

