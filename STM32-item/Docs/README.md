# 小车端分层重构

- Core：CubeMX 初始化、启动入口和中断入口。
- BSP：电机、编码器、串口、超声波和舵机硬件操作。
- Components：PID、环形缓冲、协议、滤波和轨迹规划。
- Application：app_main 入口、app_motor 控制节拍、app_control 避障、app_sensor 扫描、app_monitor 显示日志。
- Middlewares：现有 USB 中间件。
- Tests：硬件回归检查。
- Docs/legacy：原章节代码，仅供对照，不参与编译。

## 当前行为

main 调用 app_main，仍只启动电机、超声波、舵机与 PID，主循环运行自动避障。协议与位置规划保留但不自动启用。遥控端未修改。

此次仅拆分职责，不修改定时器周期、PID 参数、超时处理或避障策略。TIM1 实际配置与原注释的 10ms 冲突、测距失败被视为远距离等问题留待单独修复。

DMA、FreeRTOS 尚未实现，因此不创建空驱动或任务文件。后续有实际实现时再加入。
