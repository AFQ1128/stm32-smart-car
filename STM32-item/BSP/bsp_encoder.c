#include "bsp_encoder.h"

volatile int16_t count_encoderA = 0;   // 左轮（电机A）编码器计数
volatile int16_t count_encoderB = 0;   // 右轮（电机B）编码器计数

/*
中断回调函数：编码器 4 个引脚中任意一个电平变化都会进入这里。
（CubeMX 已把各 EXTIx_IRQHandler 汇总为 HAL_GPIO_EXTI_Callback 的调用）

STM32 的 HAL 回调不直接告诉我们是上升沿还是下降沿，所以这里用
“触发引脚此刻的电平”来判断边沿（回调运行时引脚已稳定到新电平）：
正交解码思路 —— 某相发生跳变时，读另一相当前电平即可判断方向：
  触发脚现为高(上升沿)：另一相高→正转+1，另一相低→反转-1
  触发脚现为低(下降沿)：方向与上面相反
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* —— 编码器 A（左轮）—— */
    if (GPIO_Pin == ENCODERA1_Pin)
    {
        bool b = (HAL_GPIO_ReadPin(ENCODERA2_GPIO_Port, ENCODERA2_Pin) == GPIO_PIN_SET);
        if (HAL_GPIO_ReadPin(ENCODERA1_GPIO_Port, ENCODERA1_Pin) == GPIO_PIN_SET)
            count_encoderA += (b ? +1 : -1);   // A1 上升沿
        else
            count_encoderA += (b ? -1 : +1);   // A1 下降沿
    }
    else if (GPIO_Pin == ENCODERA2_Pin)
    {
        bool a = (HAL_GPIO_ReadPin(ENCODERA1_GPIO_Port, ENCODERA1_Pin) == GPIO_PIN_SET);
        if (HAL_GPIO_ReadPin(ENCODERA2_GPIO_Port, ENCODERA2_Pin) == GPIO_PIN_SET)
            count_encoderA += (a ? -1 : +1);   // A2 上升沿
        else
            count_encoderA += (a ? +1 : -1);   // A2 下降沿
    }
    /* —— 编码器 B（右轮）—— */
    else if (GPIO_Pin == ENCODERB1_Pin)
    {
        bool b = (HAL_GPIO_ReadPin(ENCODERB2_GPIO_Port, ENCODERB2_Pin) == GPIO_PIN_SET);
        if (HAL_GPIO_ReadPin(ENCODERB1_GPIO_Port, ENCODERB1_Pin) == GPIO_PIN_SET)
            count_encoderB += (b ? +1 : -1);   // B1 上升沿
        else
            count_encoderB += (b ? -1 : +1);   // B1 下降沿
    }
    else if (GPIO_Pin == ENCODERB2_Pin)
    {
        bool a = (HAL_GPIO_ReadPin(ENCODERB1_GPIO_Port, ENCODERB1_Pin) == GPIO_PIN_SET);
        if (HAL_GPIO_ReadPin(ENCODERB2_GPIO_Port, ENCODERB2_Pin) == GPIO_PIN_SET)
            count_encoderB += (a ? -1 : +1);   // B2 上升沿
        else
            count_encoderB += (a ? +1 : -1);   // B2 下降沿
    }
}

