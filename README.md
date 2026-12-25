# GM6020 单轴速度环 · STM32H723

从 [main.c](Core/Src/main.c) 的 `GM6020_RunSpeedPIControl` 开始读。它把一帧反馈变成下一次控制输出，串口还能看到比例项和积分项各出了多少力。

## 一次实验怎么走

1. STM32H723VGT6 用 FDCAN2 接收 `0x205` 反馈。上电至少 3 秒且有新鲜反馈后，进入速度实验。
2. 每 5 ms 更新一次 PI，目标为 10 rpm，控制帧 ID 为 `0x1FF`。实验持续 5 秒，反馈超时阈值为 100 ms。
3. USART1 以 115200 波特率输出 `speed_pi`，依次是目标转速、反馈转速、误差、P、I 和控制输出。实验结束或检测到故障时，状态机会退出运行。

这是我练习电机控制的单轴工程。我在 CubeMX 和 ST HAL 生成的工程上做了反馈解析、速度 PI、限幅、状态切换与串口观测。后来在 [F407 工程](https://github.com/Ellinston/gimbal_control_F407) 继续做任务调度和其他电机实验，两边的 CAN 外设不同。

## 只编译

在 STM32CubeIDE 里选 `File → Import → Existing Projects into Workspace`，选择包含 [led_motor.ioc](led_motor.ioc) 的目录，导入 `led_motor` 后执行 Build Project。

公开快照用 Arm GNU 13.3.1 直接编译链接通过。历史有单轴台架记录，本次没有在 CubeIDE 内重新构建、烧录或复测电机。**固件满足启动条件后会主动输出，阅读和构建不需要接电机。** AI 协助整理了说明和构建检查。
