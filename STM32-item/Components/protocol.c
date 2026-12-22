#include "protocol.h"
#include "ring_buffer.h"
#include "pid.h"
static enum {
    IDLE,          // 等待帧头
    GET_FORWARD,   // 已收帧头，等待 forward 字节
    GET_TURN,      // 已收 forward，等待 turn 字节
    GET_CHECKSUM,  // 已收 turn，等待校验和字节
    GET_TAIL       // 已收校验和，等待帧尾
} uart_state = IDLE;

int16_t forward_speed = 0, turn_speed = 0;

/* 主循环：把缓冲里攒下的字节逐个喂给状态机解析 */
void uart_handler(void)
{
    while (uart_rx_available())
    {
        uint8_t c = uart_rx_read();

        static int8_t byte1 = 0, byte2 = 0;

        /*
        switch 条件语句：根据 uart_state 的不同值执行不同的代码块，实现状态机的逻辑。
        */
        
        switch (uart_state)
        {
        case IDLE:
            if (c == 0xA5)
            {
                uart_state = GET_FORWARD;   // 检测到帧头，进入下一状态
                byte1 = 0;                  // 清零中间变量
                byte2 = 0;
            }
            break;
        case GET_FORWARD:
            byte1 = (int8_t)c;              // 转换为有符号，支持负数（后退）
            uart_state = GET_TURN;
            break;
        case GET_TURN:
            byte2 = (int8_t)c;
            uart_state = GET_CHECKSUM;
            break;
        case GET_CHECKSUM:
            /*
            校验和验证：通过 (byte1 + byte2) & 0xFF 计算校验和，
            与接收到的校验字节比较，确保数据传输的准确性。
            */
            if (((byte1 + byte2) & 0xFF) == c)
            {
                uart_state = GET_TAIL;      // 校验通过，等待帧尾
            }
            else
            {
                uart_state = IDLE;          // 校验失败，复位
            }
            break;
        case GET_TAIL:
            if (c == 0x5A)                  // 帧尾校验
            {
                forward_speed = byte1 * 4;  // 前进速度（*4 放大到 -1000~1000）
                turn_speed = byte2 * 4;     // 转向速度
            }
            uart_state = IDLE;
            break;
        }
    }
}

/* ---------------- 升级后的串口控制协议：0xA5 | ctrl | forward | turn | 校验和 | 0x5A ---------------- */
static enum {
    CTRL_IDLE,          // 等待帧头
    CTRL_GET_CONTROL,   // 已收帧头，等待控制字节
    CTRL_GET_FORWARD,   // 已收 ctrl，等待 forward
    CTRL_GET_TURN,      // 已收 forward，等待 turn
    CTRL_GET_CHECKSUM,  // 已收 turn，等待校验和
    CTRL_GET_TAIL       // 已收校验和，等待帧尾
} uart_ctrl_state = CTRL_IDLE;

/* 控制字节里解析出的标志位（volatile：中断/主循环都会读写） */
volatile bool control_switch    = false;   // bit0: 总开关（false=关, true=开）
volatile bool control_mode      = false;   // bit1: 模式（false=手动, true=自动）
volatile bool control_fwd_pulse = false;   // bit2: 前进脉冲指令（2.4 位置控制用）
volatile bool control_bwd_pulse = false;   // bit3: 后退脉冲指令（2.4 位置控制用）
volatile int16_t forward_target = 100, turn_target = 0;   // 前进/转向量（速度目标）

void uart_handler_control(void)
{
    while (uart_rx_available())   /* 环形缓冲里有字节就取出来解析 */
    {
        uint8_t c = uart_rx_read();

        static int8_t byte1 = 0, byte2 = 0;
        static uint8_t byte_ctrl = 0;

        switch (uart_ctrl_state)
        {
        case CTRL_IDLE:
            if (c == 0xA5)
                uart_ctrl_state = CTRL_GET_CONTROL;   // 帧头
            break;
        case CTRL_GET_CONTROL:
            byte_ctrl = c;
            /*
            位运算解析标志位：用按位与 & 提取控制字节中各 bit 的含义，
            把总开关/模式/前后脉冲等多个布尔量打包进一个字节传输，省流量。
            */
            control_switch     = (byte_ctrl & 0x01) != 0;   // bit0: 总开关
            control_mode       = (byte_ctrl & 0x02) != 0;   // bit1: 模式
            control_fwd_pulse  = (byte_ctrl & 0x04) != 0;   // bit2: 前进脉冲
            control_bwd_pulse  = (byte_ctrl & 0x08) != 0;   // bit3: 后退脉冲
            uart_ctrl_state = CTRL_GET_FORWARD;
            break;
        case CTRL_GET_FORWARD:
            byte1 = (int8_t)c;              // 转为有符号，支持后退
            uart_ctrl_state = CTRL_GET_TURN;
            break;
        case CTRL_GET_TURN:
            byte2 = (int8_t)c;
            uart_ctrl_state = CTRL_GET_CHECKSUM;
            break;
        case CTRL_GET_CHECKSUM:
        {
            uint8_t calc = (uint8_t)((byte_ctrl + byte1 + byte2) & 0xFF);
            if (calc == c)
                uart_ctrl_state = CTRL_GET_TAIL;   // 校验通过，等帧尾
            else
                uart_ctrl_state = CTRL_IDLE;       // 校验失败，复位
            break;
        }
        case CTRL_GET_TAIL:
            if (c == 0x5A)              // 帧尾
            {
                /* /4 还原到小范围“速度目标”（编码器计数/10ms 量级） */
                forward_target = byte1 / 4;
                turn_target    = byte2 / 4;

                if (control_switch)
                {
                    if (control_mode && control_fwd_pulse)
                    {
                        int16_t magnitude = (forward_target >= 0) ? forward_target : -forward_target;
                        speedA_target = magnitude + turn_target;
                        speedB_target = magnitude - turn_target;
                    }
                    else if (control_mode && control_bwd_pulse)
                    {
                        int16_t magnitude = (forward_target >= 0) ? forward_target : -forward_target;
                        speedA_target = -magnitude + turn_target;
                        speedB_target = -magnitude - turn_target;
                    }
                    else
                    {
                        speedA_target = forward_target + turn_target;
                        speedB_target = forward_target - turn_target;
                    }
                }
                else
                {
                    speedA_target = 0;
                    speedB_target = 0;
                }
            }
            uart_ctrl_state = CTRL_IDLE;
            break;
        }
    }
}

