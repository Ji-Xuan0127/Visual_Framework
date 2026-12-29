# Visual_Framework · 达妙 DM_02

适用 **DM-MC-Board02 / STM32H723VGT6**。C11、STM32CubeH7 V1.13.1、Cortex-M7 硬浮点。外部晶振 24 MHz，系统时钟 480 MHz。工程保留 `Visual_Framework.ioc`，可在 CLion 或命令行用 CMake 构建。

**默认上电不发电机指令**，两路 24 V、一路 5 V、舵机 PWM、蜂鸣器和 IMU 加热均关闭。启动时检测 BMI088 和 W25Q64JV，不擦写外部 Flash。外部独立供电的执行器仍要有自己的急停和通信超时保护。

## 从哪里改

| 目录 | 职责 |
| --- | --- |
| [1_Middleware/Driver](User_File/1_Middleware/Driver) | CAN 中断入队、串口 DMA、USB CDC 字节流。中断不运行控制算法 |
| [1_Middleware/Algorithm](User_File/1_Middleware/Algorithm) | PID 控制器，采样间隔用秒，带输出限幅和积分抗饱和 |
| [2_Device/BSP](User_File/2_Device/BSP) | 板载电源、按键、舵机、蜂鸣器、电池电压、WS2812、BMI088、W25Q64JV |
| [2_Device/Motor](User_File/2_Device/Motor) | 大疆、达妙、高擎各自的帧格式、模式和单位。协议层不依赖 HAL |
| [2_Device/Sbus](User_File/2_Device/Sbus) | 标准 SBUS 25 字节帧，16+2 通道，丢帧、失控或 100 ms 超时离线 |
| [4_Task](User_File/4_Task) | 设备实例、总线分配、周期调度、反馈路由、控制和停机 |
| Core、Drivers、Middlewares、USB_DEVICE | CubeMX 初始化、ST HAL、CMSIS 和 USB 协议栈。自行添加的业务放在 User_File |

新增的 `.c` / `.h` 文件放在 `User_File` 任意子目录下即可由 [User_File/CMakeLists.txt](User_File/CMakeLists.txt) 自动收集。

## 定时任务

`Task_Init()` 启动五个定时器。[tsk_config_and_callback.c](User_File/4_Task/tsk_config_and_callback.c) 中的五个回调默认留空。可以直接填写函数体，也可以在自己的 `.c` 文件里定义同名函数，覆盖默认的弱定义。

| 定时器 | 周期 | 中断回调 |
| --- | --- | --- |
| TIM4 | 10 µs | `Task10us_Callback()` |
| TIM8 | 125 µs | `Task125us_Callback()` |
| TIM7 | 1 ms | `Task1ms_Callback()` |
| TIM6 | 1 s | `Task1s_Callback()` |
| TIM5 | 3600 s | `Task3600s_Callback()` |

回调在中断中执行，只放短操作。请将阻塞读写、延时和打印留在主循环。暂时不用高速中断时，可在 [tsk_config_and_callback.h](User_File/4_Task/tsk_config_and_callback.h) 将 `TASK_ENABLE_10US` 或 `TASK_ENABLE_125US` 设为 0。

主循环通过 `Task_Loop()` 调用 [tsk_background.c](User_File/4_Task/tsk_background.c)。TIM7 通知主循环执行 `control_1ms()`，漏拍时只处理最新一次。IMU 每 5 ms 轮询，电压采样和喂狗每 100 ms 执行。已有电机接口只在主循环调用，避免与中断同时修改状态。

TIM5 提供 `timestamp_us()` 和 `timestamp_ms()`，跨小时连续计时。CAN 收帧和电机接口的 `now_ms` 使用 `timestamp_ms()`，不要与 `HAL_GetTick()` 混算。

## 默认接线与电机配置

三路均为 **1 Mbit/s 经典 CAN**，硬件接收标准帧和扩展帧。下表是 [tsk_motor.c](User_File/4_Task/tsk_motor.c) 的示例配置，使用前核对电机铭牌、固件、ID、量程及机构限位。

| 总线 · RX / TX | 示例设备 | 目标和周期 | 同目录驱动还支持 |
| --- | --- | --- | --- |
| CAN1 · PD0 / PD1 | 高擎 HTDW-4530，站号 1，S2 | 输出轴 rad/s，10 ms | 5036，SDK 2.1.7 与 8353 标定，位置、限速限矩位置、力矩、制动、自由停止 |
| CAN2 · PB5 / PB6 | 达妙 J4310，CAN_ID 1，Master_ID 0 | MIT 前馈力矩 N·m，1 ms | 位置速度、速度、力位混合、特殊命令和一拖四独立协议 |
| CAN3 · PD12 / PD13 | 大疆 M3508 + C620，编号 1 | 转子 rpm，1 ms | M2006 + C610、GM6020 电压或电流模式、多电机分组发送 |

高擎沿用 `HT_Motor_Try` 的标定与报文。达妙沿用 `Basic_Framework` 的模式偏移、MIT 中点和一拖四字节序。C 移植将反馈温度统一为摄氏度，对越界指令返回失败，负满量程不会回绕。达妙示例 PMAX / VMAX / TMAX 为 12.5 / 25 / 10，必须与电机上位机一致。高擎与达妙的驱动版本不能仅靠站号推断。

- 大疆上电后主动反馈。示例独占 `0x200`，其余三个槽发零。接多台时用 `dji_group_build()` 一次填完整组再发送，留意 GM6020 与 C6 系列的 ID 重叠。
- 高擎、达妙若需主动查询，可在主循环显式执行 `motor_probe(AXIS_HT)` 或 `motor_probe(AXIS_DM)`。达妙查询需固件支持 `0x7FF / 0xCC`。不主动查询且电机不上报时，离线是正常现象。
- 确认安全后，在独立使能动作发生时调用 `motor_arm(axis, now_ms)`。达妙需等 `motor_feedback()->dm.status == DM_STATUS_ENABLED`。控制期间每 1~10 ms 调用 `motor_set_target(axis, value, now_ms)` 并检查返回值。退出时调用 `motor_stop(axis)`。
- 20 ms 未刷新目标、50 ms 无有效反馈、反馈故障或发送失败会撤销授权并尝试发送停止帧。恢复通信后必须重新解锁。CAN 断线时无法保证停止帧送达，Bus-Off 锁存后要先排查接线再复位。示例 PID 和限幅未经实机整定。

## 其余接口

| 接口 | 配置 |
| --- | --- |
| USART1 / UART7 / USART10 | 115200 8N1。USART2 / USART3 为 1 Mbit/s RS485，硬件 DE |
| UART5 | PD2，100000 8E2，只接收 SBUS。注意信号只应反相一次 |
| USB CDC | PA11 / PA12，全速模式。发送 ASCII `?` 查询运行时间、外设、毫伏值及电机在线状态，不接收运动命令 |
| SPI2 / SPI6 / OCTOSPI2 | BMI088 六轴及温度 / WS2812 / W25Q64JV 8 MiB |
| TIM1 / TIM2 / TIM12 | 舵机 0~3 依次为 PE13、PE9、PA2、PA0，50 Hz。PB15 为蜂鸣器 |
| GPIO / ADC1 | PC14、PC13、PC15 控制 24V_0、24V_1、5V。PA15 为按键，PC4 为 11 倍分压采样，PB1 加热默认关闭 |

UART 和 USB 共用 `serial_read()`、`serial_write()`，发送前复制数据，忙时返回 false。UART5 和 USB 的默认消费者在任务层。工程只开 I-Cache，启用 D-Cache 前需处理 DMA 缓冲区一致性。

## 构建

固件需要 CMake 3.22+、Ninja、Arm GNU Toolchain（建议 GCC 11 及以上）。在根目录执行，下列预设名也可换成 `Release`。

```sh
cmake --preset Debug
cmake --build --preset Debug
```

输出位于 `build/Debug/Visual_Framework.{elf,hex,bin}`。实板仍需验证供电、定时中断延迟、总线时序、传感器方向、接收机信号和机械限位。
