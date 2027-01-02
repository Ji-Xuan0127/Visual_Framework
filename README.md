# RoboForge · 达妙 DM-MC02 Visual Framework

适用 **DM-MC-Board02 / STM32H723VGT6**。C11、STM32CubeH7 V1.13.1、Cortex-M7 硬浮点。外部晶振 24 MHz，系统时钟 480 MHz。工程保留 `Visual_Framework.ioc`，可在 CLion 或命令行用 CMake 构建。

## 当前整合状态

当前 `main` 是项目的整合与发布分支，已经合并 `multiple_chassis` 和 `vofa_usb` 的功能。网页配置器、离线版、完整固件 ZIP 和本仓库源码使用同一套配置器模板生成。

- 配置器支持 Pure 纯净工程、多底盘布局、多电机实例、DJI / 达妙 / 高擎驱动配置、STEP 几何测量和 USB VOFA+ 信号选择。
- 默认原车底盘参数为轮心距 `353.88 mm`、轮半径 `76 mm`、轮速上限 `45 rad/s`、平移上限 `3.42 m/s`。这些参数用于初始化页面，生成前仍应按实物核对。
- 增量生成只更新 `project_config.json` 和 `User_File/3_Generated/`，首次导出才复制 `User_File/4_Task/`，任务层不会被增量生成覆盖。
- 在线配置器位于 [RoboForge GitHub Pages](https://ji-xuan0127.github.io/Visual_Framework/)。当前页面由 `main` 分支自动构建和发布。

配置器和主机测试已经覆盖生成校验、布局逆解、电机协议、遥控失控保护、USB VOFA 配置和 STEP 导入。真实硬件上的供电、接线、遥控接收稳定性、电机负载和机械安全仍需在架空车轮及独立急停条件下验证。

根工程按 [yssickjgd 的 dm02_test_pure](https://github.com/yssickjgd/damiao_mc02_bsp/tree/30ff2965d55afbcad500027b0e1e5031ea6f93b8/dm02_test_pure) 改写为 C11。默认选择 **Pure 纯净版**，电机实例为零。CubeMX 初始化后启动定时器、时间戳和看门狗。`Task_UserInit()` 返回后蜂鸣器以 2 kHz 短鸣 100 ms，随后自动关闭。默认的 `Task_UserInit()` 开启两路 24 V 和一路 5 V，舵机 PWM 和 IMU 加热默认关闭。只有显式配置后才启动总线收发、BMI088 或 Flash 探测。启动不会擦写 Flash，也不会解锁电机。外部供电的执行器仍要有独立急停和通信超时保护。

## 从 Pure 开始

在 `User_File/4_Task/` 下新建 `my_task.c`，包含 [dm02_pure.h](User_File/dm02_pure.h)。实现 `Task_UserInit()` 和 `Task_UserLoop()` 就能接入自己的驱动。修改 [project_config.json](project_config.json) 后应重新生成配置。移植对照、C 示例、板载驱动说明和上板检查见 [Pure C 使用指南](User_File/PURE_PORT.md)。

**旧工程首次升级请导出完整工程到新目录**，再迁移手写驱动和任务。原来的三轴工程保存在配置器的“三轴示例”中。已升级的工程可以继续使用 4 文件增量更新。

## 快速部署底盘

1. 在 **底盘配置** 选择布局并点 **启用此布局**。空工程默认在 CAN1 从编号 1 开始添加三台或四台 M3508 / C620。已有电机时可绑定已有速度轴。要指定其他总线或编号组，在启用前选 **轮组设置**。要从预设新建独立工程，选 **新建工程 → 底盘预设 → 新建底盘工程**。
2. 预设参数可直接编辑。全向轮布局可导入 STEP 测量轮半径和轮心距，导入后请核对安装角。长度用 mm，角度用 rad。俯视图中 +X 向右、+Y 向前，箭头指向车轮主动滚动正向。按轮号核对电机和安装方向，再设置轮速、平移及旋转上限。
3. FS-i6X 接 UART5，HWT101CT 接 UART7。左杆平移，**右 Y 指定目标航向，右 X 和 SWB 无功能**。右 Y 回中时底盘会转回上电后首次有效的航向。仅需平移可关闭“右 Y 定角”。
4. **架空车轮，准备独立急停，关闭 SWA，摇杆回中后再上电。** 核对 `Task_UserInit()` 的三路供电，确认遥控、所需航向和所有绑定电机反馈在线。原车模式使能时即响应杆位，失控恢复后先关再开 SWA。

**导入 STEP 自动测量** 支持三轮和四轮全向底盘。选择 `.step` 或 `.stp` 文件（最大 128 MiB），核对竖直轴、轮组和尺寸后点 **确认回填**。单位按文件自动换算到毫米。若车轮与车架合并为一个实体，可用俯视和侧视两点量测。模型只在浏览器内处理，复杂装配建议仅导出车架和车轮。解析器和许可见 [occt](tools/configurator/static/occt/NOTICE.txt)。

| 布局 | 需要测量的参数 |
| --- | --- |
| 原车四轮全向 | 初值为 π/4、力臂 353.88 mm、轮半径 76 mm、轮速 45 rad/s 和平移上限 3.42 m/s |
| 四轮全向 · 对称可调角 | 轮心到中心的距离和轮 1 滚动角。矩形切向布置可直接用左右轮距与前后轴距换算 |
| 三轮全向 | 轮心到中心的距离或等边三角形边长，轮 1 滚动角可调 |
| 四轮麦克纳姆 · X 型 | 左右轮距和前后轴距，按左前、右前、右后、左后绑定 |
| 独立轮位 · 3 或 4 轮 | 逐轮填写轮心坐标、滚动角、滚子偏角，可单独指定半径。适用于非对称或非切向布置 |

**旧底盘工程首次升级须完整导出到新目录并迁移手写任务。** 增量包不含新版解算器和任务。旧配置未指定布局时沿用 π/4 四轮全向，原有 `heading: false` 会保留。使用同版底座后，可增量切换布局。

[底盘接线、轮序、单位与调试说明](User_File/3_Module/Chassis/README.md) 随完整工程导出。框架仓库中的 `tools/configurator/examples/RC_Chassis.json` 使用原车的航向双环参数，需要 UART7 上的 HWT101CT。示例可导入网页，也可从仓库根目录执行以下命令，最后一个参数为框架目录外的绝对路径。

```sh
python tools/configurator/generator.py generate tools/configurator/examples/RC_Chassis.json /tmp/exports
```

## USB · VOFA+ 波形

1. 新建底盘工程，或单独启用 FS-i6X 遥控器。在 **VOFA+ 波形** 开启 **输出波形**，配置器会自动启用 USB CDC 和绘图驱动。默认每 5 ms 发一帧，可选 5、10、20、50、100 ms。
2. 点击 **只看这组** 或逐项勾选。页面按原车顺序从 CH0 连续编号。例如只选四轮，CH0～CH3 对应轮 1～4。再勾选 X、Y，CH0、CH1 对应 X、Y，四轮移到 CH2～CH5。
3. 生成、编译并烧录后，用数据线连接板载 USB，在 VOFA+ 选择对应的虚拟串口和 **JustFloat**。更改信号或周期需要重新生成、编译和烧录。旧工程首次使用请完整导出到新目录，再迁移手写任务。

四轮底盘开启定角时，默认 22 路与 `RC_Chassis_11.2` 的 `Vofa_Send_Data()` 顺序一致。另选「底盘诊断」可观察解锁条件和主循环漏拍，单独勾选时按页面显示的通道号读取。

| 通道 | 信号 | 单位 |
| --- | --- | --- |
| CH0～9 | 右 X、左 Y、右 Y、左 X、VRA、VRB、SWA、SWB、SWC、SWD | SBUS 原始刻度 |
| CH10～13 | 限幅后的 X、Y、旋转、平移合速度指令 | m/s、m/s、rad/s、m/s |
| CH14～17 | 轮 1～4 的电机输出轴实测角速度 | rad/s |
| CH18～19 | 相对上电零位的当前航向、目标航向 | ° |
| CH20～21 | 航向外环角速度给定、陀螺仪 Z 轴角速度 | rad/s |
| CH22～23（可选） | 底盘状态码、累计漏拍数 | 见下文、次 |

三轮底盘开启定角时默认 21 路。轮速占 CH14～16，航向组顺移到 CH17～20，另选的两个诊断信号为 CH21～22。自选信号时以页面的连续编号为准。

状态码按当前条件显示。0 表示运行，1 表示串口接收未就绪，2 表示遥控离线，3 表示航向离线，4 表示 CAN 未就绪或 Bus-Off，5～8 表示轮 1～4 中对应的轮子离线（三轮仅用 5～7），9 表示 SWA 关闭，10 表示尚未解锁，11 表示等待电机使能。排查时请先架空车轮并关闭 SWA。确认状态为 9 后再回中、切换 SWA。恢复通信不会代替手动解锁。

启用 VOFA 后，USB 中断优先级低于 UART、DMA、CAN 和 TIM7。主循环漏拍后暂停一个采样周期，累计漏拍数只在后续成功发送的波形中更新。升级旧工程请完整导出到新目录，增量更新会保留旧驱动和手写任务。

航向组需要启用 HWT101CT。电机离线时对应轮速显示 0。波形输出期间暂停 USB 的 `?` 文本查询，USB 忙时跳过本帧。采样逻辑在 [tsk_usb_vofa.c](User_File/4_Task/tsk_usb_vofa.c)，通道表由配置器写入 `User_File/3_Generated/app_generated.c`。

## 角度与角速度单位

**配置版本 2** 的角位置一律用 rad，角速度一律用输出轴 rad/s。速度轴的 `motor_set_target()` 可直接传入轮速，`motor_read_motion(axis, now_ms, &motion)` 对四种驱动均返回 `position_rad`、`velocity_rad_s`。离线时返回 false 并清零。各驱动的零点与多圈能力仍有差别。平移用 m/s，力矩用 N·m，原始控制模式保留电调刻度。

旧版配置导入时自动按型号原装减速比换算大疆速度限幅及 Kp/Ki/Kd，其他模式保持原值。**请使用新版完整底座**，本地选择“另存为新工程”，在线下载完整 ZIP。迁移自己的任务时保留新版主循环接入点，并核对旧代码中的转速常量。对于原先的转子 rpm 数值，换算系数为 `2π / (60 × 减速比)`，目标值乘该系数，速度 PID 三项增益除以该系数。更换过减速箱时请按实物重新计算。增量包只用于同版本底座。

## 桌面配置快捷操作

本地网页、在线版和离线 HTML 共用同一套界面。未启用底盘时，选择布局只会更新预览。已启用时，切换布局会更新当前配置，可在下一次编辑前点 **撤销切换** 恢复。

- 点击俯视图轮号定位绑定行，点行末箭头进入对应电机。点击左侧 CAN 总线可直接筛选电机。
- 在右侧校验面板点击错误信息，可跳到相应设置。底盘参数中的长小数只在显示时缩短，编辑和导出保留原值。
- `Alt+1` 至 `Alt+5` 依次切换底盘、电机、遥控器、硬件和波形分区。在电机或硬件页按 `/` 搜索，按 `?` 查看帮助。

## 在线配置

**[打开 RoboForge 网页配置器](https://ji-xuan0127.github.io/Visual_Framework/)**，无需安装 Python。配置、STEP 导入和工程导出均在浏览器内处理。

当前 `main` 已包含多底盘、多电机部署、STEP 几何测量、VOFA+ 波形配置和 RoboForge UI。在线页面、离线 HTML 和完整固件 ZIP 使用同一份配置器源码生成。

- 新建工程时可选择 Pure 纯净版、原车四轮全向、四轮全向、三轮全向、麦克纳姆和独立轮位布局。
- 选择底盘布局后可绑定多台 DJI、达妙和高擎电机，配置总线、ID、控制模式和参数。
- 导入 `.step` 或 `.stp` 文件可以辅助测量轮半径和轮心距。确认回填前请核对单位、竖直轴、轮组和安装方向。
- 开启 VOFA+ 后可选择轮速、底盘速度、遥控器通道和诊断状态等波形信号。更改配置后需要重新生成、编译并烧录。
- 调整已有工程时，导入根目录的 `project_config.json`，下载增量包并解压到原工程根目录。增量包只替换 `project_config.json` 和 `User_File/3_Generated/`，不会覆盖 `User_File/4_Task/`。
- 旧工程首次迁移建议下载完整工程到新目录，再迁移手写任务和自定义驱动。增量包只适用于同一底座版本。

## 本地网页配置

在框架仓库根目录运行 `.\tools\configurator\start.bat`，浏览器会打开 `http://127.0.0.1:8765/`。需要 Python 3.10+，首次启动会在工具自己的 `.venv` 安装依赖。固件编译工具见文末。按 Ctrl+C 关闭服务。

1. 从 Pure 纯净版、底盘预设、三轴示例或最小工程开始，勾选模块，按总线添加电机。可用十进制或 `0x` 十六进制填写编号及达妙 Master ID。页面依据协议计算 TX/RX ID，检查重号、共享帧槽位和依赖。
2. 工程名以英文字母开头，可含数字、下划线和短横线。选择框架目录外的父目录，例如 `D:\STM32_Project\导出工程`，点“生成工程”，再选择 Debug 或 Release 编译。新工程可独立使用 CMake，目录里不包含配置器。
3. 再次调整时，在原配置器中点“打开工程”，填入含 `project_config.json` 的工程根目录。增量生成仅替换该 JSON 和 `User_File/3_Generated/` 中的 `app_config.h`、`app_generated.c`、`app_modules.cmake`。任务层只在首次导出时复制。若手写代码引用了被删除或改名的轴，需同步修改引用。

模块开关控制用户层编译、收发和设备任务。Pure 算法库使用随工程提供的 CMSIS-DSP Cortex-M7 硬浮点库。Pure 下标有“库已编译”的设备可手动调用，勾选设备才会启动对应的前台任务。只打开并编译信任的工程，编译会运行目标工程的 CMake 脚本。

## 从哪里改

| 目录 | 职责 |
| --- | --- |
| [1_Middleware/Driver](User_File/1_Middleware/Driver) | ADC、FDCAN、OSPI、SPI、UART、USB、WDG 和字节流队列 |
| [1_Middleware/Algorithm](User_File/1_Middleware/Algorithm) | 矩阵、复数、四元数、PID、斜坡、状态机、队列、FIR、KF 与 EKF |
| [2_Device/BSP](User_File/2_Device/BSP) | 板载电源、按键、舵机、蜂鸣器、电池电压、WS2812、BMI088、W25Q64JV |
| [2_Device/Motor](User_File/2_Device/Motor) | 大疆、达妙、高擎各自的帧格式、模式和单位。协议层不依赖 HAL |
| [2_Device/Plotter](User_File/2_Device/Plotter) · [Powermeter](User_File/2_Device/Powermeter) | Serialplot、VOFA+、UART 和 CAN 功率计 |
| [2_Device/Sbus](User_File/2_Device/Sbus) | 标准 SBUS 25 字节帧，16+2 通道，丢帧、失控或 100 ms 超时离线 |
| [2_Device/Remote](User_File/2_Device/Remote) | FS-i6X 十通道映射、摇杆校准和开关判定 |
| [2_Device/WIT_IMU](User_File/2_Device/WIT_IMU) | UART7 接收 HWT101CT 航向和 Z 轴角速度 |
| [3_Module/Chassis](User_File/3_Module/Chassis) | 三轮与四轮通用逆解、等比限幅与可选航向双环 |
| [3_Generated](User_File/3_Generated) | 自动生成的模块清单、开关、实例表和共享帧分配 |
| [4_Task](User_File/4_Task) | 手写任务、周期调度、反馈路由、控制和停机 |
| Core、Drivers、Middlewares、USB_DEVICE | CubeMX 初始化、ST HAL、CMSIS 和 USB 协议栈。自行添加的业务放在 User_File |

手写的 `.c` / `.h` 文件放在 `User_File` 中的非生成目录下即可由 [User_File/CMakeLists.txt](User_File/CMakeLists.txt) 自动收集。缺少生成文件时回退到 Pure 空白入口。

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

纯净入口在 TIM7 每 1 ms 喂狗。启用电机、收发端口、BMI088 或 Flash 后，`Task_Loop()` 先运行 [tsk_background.c](User_File/4_Task/tsk_background.c) 再执行用户循环。TIM7 通知主循环执行 `control_1ms()`，漏拍只处理最新一次。电压读取和喂狗每 100 ms 在前台执行。BMI088 优先使用数据就绪中断与 SPI2 DMA，失效后回退到 5 ms 轮询。已有电机接口只在主循环调用。

TIM5 提供 `timestamp_us()` 和 `timestamp_ms()`，跨小时连续计时。CAN 收帧和电机接口的 `now_ms` 使用 `timestamp_ms()`，不要与 `HAL_GetTick()` 混算。

## 三轴示例的接线与电机配置

三路均为 **1 Mbit/s 经典 CAN**。配置器启用的总线接收标准帧和扩展帧。下表对应仓库中的 `tools/configurator/examples/Three_Axis.json`。使用前核对电机铭牌、固件、ID、量程、总线负载及机构限位。

| 总线 · RX / TX | 示例设备 | 目标和周期 | 同目录驱动还支持 |
| --- | --- | --- | --- |
| CAN1 · PD0 / PD1 | 高擎 HTDW-4530，站号 1，S2 | 输出轴 rad/s，10 ms | 5036，SDK 2.1.7 与 8353 标定，位置、限速限矩位置、力矩、制动、自由停止 |
| CAN2 · PB5 / PB6 | 达妙 J4310，CAN_ID 1，Master_ID 0 | MIT 前馈力矩 N·m，1 ms | 位置速度、速度、力位混合、特殊命令和一拖四独立协议 |
| CAN3 · PD12 / PD13 | 大疆 M3508 + C620，编号 1 | 输出轴 rad/s，1 ms | M2006 + C610、GM6020 电压或电流模式、多电机分组发送 |

高擎沿用 `HT_Motor_Try` 的标定与报文。达妙沿用 `Basic_Framework` 的模式偏移、MIT 中点和一拖四字节序。C 移植将反馈温度统一为摄氏度，对越界指令返回失败，负满量程不会回绕。达妙示例 PMAX / VMAX / TMAX 为 12.5 / 25 / 10，必须与电机上位机一致。高擎与达妙的驱动版本不能仅靠站号推断。

- 名为 `left` 的实例对应 `AXIS_LEFT`。在主循环用 `motor_feedback_at(AXIS_LEFT)` 读取该轴反馈。`motor_feedback()` 保留默认示例的用法，返回各类首台电机的快照。
- 大疆和达妙一拖四由任务层按总线和发送 ID 合帧，同一帧的各个槽独立控制。大疆示例独占 `0x200`，其余三个槽发零。留意 GM6020 与 C6 系列的 ID 重叠。
- 高擎、达妙若需主动查询，可在主循环显式执行 `motor_probe(AXIS_HT)` 或 `motor_probe(AXIS_DM)`。达妙查询需固件支持 `0x7FF / 0xCC`。不主动查询且电机不上报时，离线是正常现象。
- 确认安全后，在独立使能动作发生时调用 `motor_arm(axis, now_ms)`。传统达妙需等 `motor_feedback_at(axis)->dm.status == DM_STATUS_ENABLED`。控制期间每 1~10 ms 调用 `motor_set_target(axis, value, now_ms)` 并检查返回值。退出时调用 `motor_stop(axis)`。
- 20 ms 未刷新目标、50 ms 无有效反馈、反馈故障或发送失败会撤销授权并尝试发送停止帧。恢复通信后必须重新解锁。CAN 断线时无法保证停止帧送达，Bus-Off 锁存后要先排查接线再复位。示例 PID 和限幅未经实机整定。

## 其余接口

| 接口 | 配置 |
| --- | --- |
| USART1 / UART7 / USART10 | 115200 8N1。USART2 / USART3 为 1 Mbit/s RS485，硬件 DE |
| UART5 | PD2，100000 8E2，只接收 SBUS。注意信号只应反相一次 |
| USB CDC | PA11 / PA12，全速模式。关闭 VOFA+ 输出时可发送 ASCII `?` 查询运行时间、外设、毫伏值及电机在线状态，不接收运动命令 |
| SPI2 / SPI6 / OCTOSPI2 | BMI088 六轴及温度 / WS2812 / W25Q64JV 8 MiB |
| TIM1 / TIM2 / TIM12 | 舵机 0~3 依次为 PE13、PE9、PA2、PA0，调用 `board_init()` 后为 50 Hz。PB15 为蜂鸣器 |
| GPIO / ADC1 | PC14、PC13、PC15 控制 24V_0、24V_1、5V。PA15 为按键，PC4 为 11 倍分压采样，PB1 加热默认关闭 |

勾选端口后，UART 和 USB 共用 `serial_read()`、`serial_write()`，发送前复制数据，忙时返回 false。UART5、UART7 和 USB 的消费者按配置挂接到任务层。手写 Pure 工程可用 `UART_Init()` 和 `USB_Init()` 注册回调。工程只开 I-Cache，启用 D-Cache 前需处理 DMA 缓冲区一致性。

## 构建

固件需要 CMake 3.22+、Ninja、Arm GNU Toolchain（建议 GCC 11 及以上）。在根目录执行，下列预设名也可换成 `Release`。

```sh
cmake --preset Debug
cmake --build --preset Debug
```

输出位于 `build/Debug/<工程名>.{elf,hex,bin}`。实板仍需验证供电、定时中断延迟、总线时序、传感器方向、接收机信号和机械限位。

## 框架测试与离线配置器

在框架仓库根目录执行。使用已安装 Jinja2 的 Python 环境。`--host` 需要桌面 GCC，`--build` 需要 Arm 交叉编译工具链。Linux 可加 `--sanitize` 使用 ASan 和 UBSan 检查内存和未定义行为。测试工程在系统临时目录创建并自动清理。

```sh
python tools/configurator/tests/test_configurator.py --host --build
python tools/configurator/tests/check_pages.py
```

网页对照测试和离线打包需要 Node.js。打包前请将已有的 `build/pages` 移到备份目录，保持输出目录为空。

```sh
npm install --ignore-scripts --no-audit --no-fund --prefix build/pages-check fflate@0.8.2
python tools/configurator/pages/build.py --offline
```

生成的 `build/pages/DM02_Pure_Configurator.html` 内嵌固件底座与压缩库，可单独复制到离线电脑上，用浏览器打开并导出工程。
