# DM-MC02 Pure C 使用指南

移植基线为 [yssickjgd/damiao_mc02_bsp 的 dm02_test_pure，30ff296](https://github.com/yssickjgd/damiao_mc02_bsp/tree/30ff2965d55afbcad500027b0e1e5031ea6f93b8/dm02_test_pure)。原始 BSP、算法及设备实现来自 yssickjgd 与 USTC-RoboWalker。移植范围是 Pure 子工程。原项目中的高擎、SBUS、FS-i6X、HWT101CT 和底盘继续作为扩展模块。

## 选择入口

| 需要 | 操作 | 启动行为 |
| --- | --- | --- |
| 手写 C 任务 | 新建 → Pure 纯净版 | 0 个电机实例。初始化 CubeMX 外设和五个定时器，设备协议库待调用 |
| 按需裁剪 | 新建 → 最小工程 | 保留基础 BSP、时间戳与任务入口，可逐项加驱动 |
| 恢复原三轴配置 | 新建 → 三轴示例 | CAN1 高擎、CAN2 达妙、CAN3 大疆，保留反馈与保护任务 |
| 快速部署底盘 | 新建 → 底盘预设，或在 Pure 工程中添加[三轮或四轮底盘](3_Module/Chassis/README.md) | 生成轮位和速度环。默认左杆平移，右 Y 定角，右 X、SWB 不参与控制 |

所有预设共用同一套 C11 底座。选择 Pure 会把手写代码所需的库加入构建。没有被调用的函数可由链接器移除。若要自动管理收发、采集或电机实例，请勾选相应端口或设备。标记为“库已编译”的设备默认不会在上电时探测。

### 写入第一个任务

启用 Pure，在 `User_File/4_Task/my_task.c` 中放入以下内容。每次按下板载按键时，调试器中的 `presses` 加一。无需开启外接电源或连接电机。

```c
#include "dm02_pure.h"

static bsp_key_t button;
static volatile uint32_t presses;

void Task_UserInit(void)
{
    bsp_key_init(&button);
}

void Task1ms_Callback(void)
{
    static unsigned divider;
    if (++divider == 50) {
        divider = 0;
        bsp_key_read_50ms(&button);
    }
    if (bsp_key_process_1ms(&button) == BSP_KEY_PRESS) ++presses;
}
```

CMake 自动收集 `User_File` 非生成目录中的额外 `.c` 和头文件目录。保留 [tsk_config_and_callback.c](4_Task/tsk_config_and_callback.c) 的弱定义，在自己的文件实现所需的同名函数。每个强定义只保留一份。

- `Task_Init()` 先建立 TIM5 时基，依次启动 TIM4、TIM5、TIM6、TIM7、TIM8，再初始化已选择的前台设备，执行一次 `Task_UserInit()`，返回后蜂鸣器以 2 kHz 短鸣 100 ms 并自动关闭。完成前 `init_finished` 为假，用户收包回调尚未开放。初始化代码须有超时。
- `Task_Loop()` 先运行已启用的前台任务，再调用 `Task_UserLoop()`。解析协议、计算姿态、收发电机目标、执行较长操作都放在这里。
- TIM4、TIM8、TIM7、TIM6、TIM5 分别触发 `Task10us_Callback`、`Task125us_Callback`、`Task1ms_Callback`、`Task1s_Callback` 和 `Task3600s_Callback`。GPIO 事件转交 `Task_GPIO_EXTI_Callback(pin)`。在中断里避免延时、打印、阻塞读写和矩阵运算。
- 纯净入口按 Pure 在 TIM7 每 1 ms 喂 IWDG。启用前台设备后改为前台每 100 ms 喂狗，使主循环卡死时仍能复位。完全手写的电机控制任务也应有独立超时停机保护。
- `timestamp_us()` 返回连续 64 位微秒，`timestamp_ms()` 返回 32 位毫秒。用无符号相减处理计数回绕。TIM5 溢出进位独立于用户回调，不要在回调里重复进位。

## C++ 到 C 的模块对照

| Pure 模块 | C11 入口及约定 |
| --- | --- |
| [Basic](1_Middleware/Algorithm/Basic/alg_basic.h)、[Complex](1_Middleware/Algorithm/Complex/alg_complex.h) | 大小端、求和、sinc、区间映射、周期归一化和复数运算。角度用 rad |
| [Matrix](1_Middleware/Algorithm/Matrix/alg_matrix.h)、[Quaternion](1_Middleware/Algorithm/Quaternion/alg_quaternion.h) | 行优先，最大 8×8，形状错误或奇异逆返回 false。四元数顺序 w、x、y、z，欧拉角 yaw、pitch、roll |
| [Queue](1_Middleware/Algorithm/Queue/alg_queue.h)、[FSM](1_Middleware/Algorithm/FSM/alg_fsm.h)、[Slope](1_Middleware/Algorithm/Slope/alg_slope.h) | 调用方提供队列存储，队满拒绝覆盖。状态切换重置计时。斜坡加减量按每拍配置 |
| [PID](1_Middleware/Algorithm/PID/alg_pid.h) | `alg_pure_pid_step` 对应 Pure 的前馈、死区、变速积分、积分分离、微分先行。原有 `alg_pid_step` 继续用于生成的电机环，保留抗饱和、无效输入复位和原参数语义 |
| [Frequency](1_Middleware/Algorithm/Filter/Frequency/alg_filter_frequency.h) | 偶数阶 FIR，调用方提供工作区。支持低通、高通、带通、带阻，按通带增益归一化 |
| [Kalman](1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h)、[EKF](1_Middleware/Algorithm/Filter/EKF/alg_filter_ekf.h) | 预测与更新分离，Joseph 协方差更新。EKF 由模型函数同时返回函数值和两个雅可比矩阵 |
| [ADC](1_Middleware/Driver/ADC/drv_adc.h)、[Power](2_Device/BSP/Power/bsp_power.h) | ADC1 16 位循环 DMA，分段求均值。先 `ADC_Init(&hadc1, ADC_BUFFER_SIZE)` 再读 `board_battery_read`。使用 3.3 V 和 11 倍分压 |
| [CAN](1_Middleware/Driver/CAN/drv_can.h) | 手动 `CAN_Init(&hfdcan1, callback)` 接标准数据帧。配置器启用的总线也接收扩展帧，支持高擎。接收时间取自中断，Bus-Off 锁存并撤销挂起发送 |
| [UART](1_Middleware/Driver/UART/drv_uart.h)、[USB](1_Middleware/Driver/USB/drv_usb.h) | UART1、2、3、5、7、10 支持 `UART_Init`，UART5 为只接收。USB CDC 使用 `USB_Init`。回调缓冲区由驱动复用，需要保留时及时复制 |
| [SPI](1_Middleware/Driver/SPI/drv_spi.h)、[OSPI](1_Middleware/Driver/OSPI/drv_ospi.h) | SPI2 使用 DMA，SPI6 使用阻塞发送。OCTOSPI2 使用 MDMA、状态匹配和独立命令。DMA 完成前不能重写发送缓冲 |
| [WDG](1_Middleware/Driver/WDG/drv_wdg.h)、[Timestamp](1_Middleware/System/Timestamp/sys_timestamp.h) | TIM5 每小时回绕，独立看门狗，`sys_time_us_t` 保存有符号微秒时长 |
| [Buzzer](2_Device/BSP/Buzzer/bsp_buzzer.h)、[Key](2_Device/BSP/Key/bsp_key.h)、[WS2812](2_Device/BSP/WS2812/bsp_ws2812.h) | 频率 Hz、响度 0~1，按键四态，单颗 GRB 灯珠。兼容原 [board_* 接口](2_Device/BSP/Board/bsp_board.h) |
| [BMI088](2_Device/BSP/BMI088/bsp_bmi088.h)、[姿态](2_Device/BSP/BMI088/bsp_bmi088_fusion.h) | 轮询或 EXTI + SPI2 DMA。4 维四元数 EKF，输出机体及里程计坐标系加速度和角速度 |
| [W25Q64JV](2_Device/BSP/W25Q64JV/bsp_w25q64jv.h) | 同步读写、异步页操作、扇区与块擦除、显式整片擦除、只读映射。写前检查 1→0，写后和擦除后回读 |
| [DJI](2_Device/Motor/Motor_DJI/dvc_dji_control.h)、[DM](2_Device/Motor/Motor_DM/dvc_motor_dm.h)、[一拖四](2_Device/Motor/Motor_DM/dvc_dm_group_control.h) | 位置、速度、力矩环及前馈。位置为 rad，角速度为输出轴 rad/s，转矩为 N·m。发送之前由应用完成使能判断并合并同组槽位 |
| [Serialplot](2_Device/Plotter/Serialplot/dvc_serialplot.h)、[VOFA+](2_Device/Plotter/Vofa/dvc_vofa.h) | 最多 24 个通道，连续数值数组代替变参指针。编码后用 `plotter_send_uart` 或 `plotter_send_usb` 发送。`plotter_feed` 仅解析白名单内的 `name=value#` |
| [Powermeter](2_Device/Powermeter/dvc_powermeter.h) | UART 默认帧头 0xAB，CAN 负载为两个小端 float，100 ms 超时清零。应用先匹配总线与 ID |

## 接入额外驱动

1. 旧工程先保存 `project_config.json` 和手写文件。用新版配置器加载旧工程并选择“另存为新工程”，或导入配置后下载完整 ZIP。保留新底座的 `Core`、`USB_DEVICE`、`app_options.h` 和任务入口。
2. 将手写设备文件放到 `User_File/2_Device`，将应用接入 `4_Task`。老的 HAL 回调若需要保留逻辑，迁移到驱动监听函数、EXTI 钩子或前台处理，避免重复定义同名 HAL 回调。
3. 项目中已启用的 CAN 和 UART 端口由前台配置管理。可在 `Task_UserInit` 为同一端口注册额外监听，驱动仍投递一次到原队列。不要再次调用 HAL 启动第二份 DMA。监听函数在中断中运行，数据应复制后在前台解析。不要从另一处抢读 SBUS 和 HWT101CT 的队列。USB 的 `USB_ReceiveCallback` 已调用原来的 `serial_usb_rx_isr`，无需再次入队。
4. 扩展控制使用 `motor_arm`、`motor_set_target`、`motor_stop`，同一 ID 的帧只能有一个发送者。Pure 的单独 DJI 控制器需手动设置 `torque_limit_nm`，只计算 `dji_command_t`，随后用 `dji_group_build` 合并。GM6020 电压版继续使用原始电压刻度。
5. 后续同版更新只替换根配置和 `3_Generated` 下的三个托管文件。缺少生成文件时回退到 Pure 空白入口。

## 板级差异与上板验证

- CubeMX 引脚、主时钟、外设和定时器周期对齐 Pure。保留本工程 STM32CubeH7 V1.13.1、GCC 启动文件、Flash 链接脚本与 USB 产品标识。PA1、PA3 保持上拉，PB1 保持下拉。默认只开 I-Cache。
- 三路 CAN 保留 Pure 中的合帧缓冲区，例如 `CAN1_0x1fe_Tx_Data`。调度器不会自动发送示例帧。手动调用 `TIM_1ms_CAN_PeriodElapsedCallback()` 会在手写模式的 CAN1 发送一次 0x1FE，须先确认接收设备、使能状态与目标时效。配置器管理 CAN1 时此示例不发送，受管总线禁止自动重发过期目标。
- UART 字节流模式使用循环 DMA 和直传，手动 Pure 模式使用普通 DMA 双缓冲。
- BMI088 启用后读取 `Task_Status()->imu` 和 `attitude`，先检查 `imu_valid`、`attitude_valid`。沿用 Pure 的噪声矩阵和加速度卡方门限。默认使用单位校准矩阵、零偏移，可向 `bmi088_fusion_init` 传入本板实测参数。六轴 IMU 的航向会漂移，底盘定角仍用 UART7 上的 HWT101CT。
- BMI088 采集期间由它独占 SPI2 和完成回调。若需自行驱动此端口，请关闭配置器中的自动采集。手写采集可先调用 `bmi088_stream_stop()` 释放回调。电压采样 100 ms 没有更新时，`board_battery_read` 返回 false。
- PB1 直接控制 24 V 加热负载。默认关闭。只有确认温度、电压和硬件正常后才可显式调用 `bmi088_heater_enable(true)`。已启用 BMI088 的前台每 128 ms 更新，达到 50 ℃ 停止加热，过温、无效输入或 250 ms 未刷新时撤销使能。
- W25Q64JV 初始化会把普通单线读取调至 30 MHz，检查 JEDEC ID，保留芯片的非易失 QE 配置。异步操作需要在前台持续调用 `w25q64_poll`，同一时刻只允许一项操作。映射期间禁止写入，退出前停止访问映射窗口。擦除不可恢复，先备份数据。
- 先断开执行器供电，检查电压、时间戳、串口和 CAN 反馈，再确认传感器安装方向。架空车轮、准备独立急停、限制速度和电流后再使能。必须实机验证中断延迟、总线负载、失联停机、重新使能和热保护。

CMSIS-DSP 的 `arm_math.h` 和 `libarm_cortexM7lfsp_math.a` 取自上述 Pure 目录。Arm 模块的许可证见 [CMSIS LICENSE](../Drivers/CMSIS/LICENSE.txt)。
