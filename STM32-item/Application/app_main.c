#include "app_main.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include "bsp_ultrasonic.h"
#include "app_motor.h"
#include "app_control.h"
void app_main(void)
{
    init_motor();          // 电机 PWM
    init_ultrasonic();     // 超声波
    init_servo();          // 舵机

    start_pid_timer();     // 10ms 定时中断，pid_task 默认 = 速度 PID

    while (1)
    {
        auto_drive_logic();
    }
}
