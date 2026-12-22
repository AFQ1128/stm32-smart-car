#include "bsp_motor.h"
extern TIM_HandleTypeDef htim3;
void init_motor(void)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

#define MAX_SPEED 1000
#define MOTOR_B_INVERT 0

void set_motor_speed(int motor_id, int speed)
{
    uint16_t in1, in2;            // 方向引脚掩码（值是 GPIO_PIN_xx，uint16_t）
    GPIO_TypeDef *port1, *port2;  // 方向引脚所在端口（值是 GPIOB 等，是 GPIO_TypeDef* 指针）
    uint32_t ch;                  // 定时器通道
    if (motor_id == 0)
    {
        in1 = IN1_A_Pin; 
        in2 = IN2_A_Pin; 
        port1 = IN1_A_GPIO_Port;
        port2 = IN2_A_GPIO_Port;
        ch = TIM_CHANNEL_1;
    }
    else
    {
        in1 = IN1_B_Pin;
        in2 = IN2_B_Pin;
        port1 = IN1_B_GPIO_Port;
        port2 = IN2_B_GPIO_Port;
        ch = TIM_CHANNEL_2;
#if MOTOR_B_INVERT
        speed = -speed;
#endif
    }

    if (speed > 0)
    {
        HAL_GPIO_WritePin(port1, in1, GPIO_PIN_SET);    // IN1/IN2 对调以纠正接线反向
        HAL_GPIO_WritePin(port2, in2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, ch, speed);            // 正转，占空比 = speed
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(port1, in1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, in2, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, ch, -speed);           // 反转，占空比 = -speed
    }
    else
    {
        HAL_GPIO_WritePin(port1, in1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port2, in2, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, ch, 0);
    }
}

void drive(int forward_speed, int turn_speed)
{

    int left_motor_speed = forward_speed + turn_speed;   // 左轮速度 = 前进速度 + 转向速度
    int right_motor_speed = forward_speed - turn_speed;  // 右轮速度 = 前进速度 - 转向速度

    /*
    速度限幅：通过检查计算后的速度值是否超过 MAX_SPEED 阈值，
    将左右轮速度限制在 [-1000, 1000] 范围内，防止电机驱动芯片过载。
    */
    if (left_motor_speed > MAX_SPEED)  left_motor_speed = MAX_SPEED;
    if (left_motor_speed < -MAX_SPEED) left_motor_speed = -MAX_SPEED;
    if (right_motor_speed > MAX_SPEED) right_motor_speed = MAX_SPEED;
    if (right_motor_speed < -MAX_SPEED) right_motor_speed = -MAX_SPEED;

    set_motor_speed(0, left_motor_speed);   // 控制左轮
    set_motor_speed(1, right_motor_speed);  // 控制右轮
}

/* huart1(USART1) 由 CubeMX 生成，供第 7/8 节蓝牙透传使用 */
extern UART_HandleTypeDef huart1;

/* ---------- USART1 环形缓冲区的接收与发送 ----------
 * F103 串口只有一个字节的接收缓冲，不会自动放到环形缓存区中，
 * 因此要手动配置中断，每次收到新的字符自动放置到环形缓冲区中。
 * 关于中断将在 2.1 中更详细介绍，这里只大概理解即可
*/

