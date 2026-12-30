# 四轮全向底盘与 FS-i6X

移植基线为 [Ji-Xuan0127/RC_Chassis_11.2 · 0714feb](https://github.com/Ji-Xuan0127/RC_Chassis_11.2/tree/0714febbc7f44f9c96ea2a92bdfbdb450d9eb2bf/User_File)。四轮分解来自 `3_Module/Chassis`，功能通道顺序来自 `2_Device/Remote` 的 `Remote_callback`，摇杆、航向与动作控制来自 `4_Task/tsk_chassis_action.cpp`。保留 C11 主工程的串口队列、SBUS 同步、CAN 反馈路由和单轴保护。未接入原车吸盘、VOFA、上电供电或传感器写寄存器流程。

## 选择部署方式

| 操作 | 适合的硬件 |
| --- | --- |
| 新建 → 四轮底盘 | CAN1 的四台 M3508，编号 1～4，UART5 遥控，UART7 航向反馈，右 Y 定角 |
| 添加四轮预设 | 保留已有电机，在指定 CAN 上新增 1～4 或 5～8 号 M3508，冲突时取消添加 |
| 勾选四轮全向底盘 | 手动绑定已有电机。每个轮位选不同的速度轴，可分别翻转方向 |
| 单独勾选 FS-i6X | 只做通道映射，可从 `Task_Status()->controller` 读取，不执行底盘任务 |
| 右 Y 定角（默认开启） | 需要 HWT101CT 输出航向和角速度。缺少任一类有效帧时禁止底盘运行。取消勾选后只平移 |

`project_config.json` 的 `modules` 加入 `"chassis"` 会自动引入 `remote → sbus → uart5 → serial`。只启用 `"remote"` 也可使用默认映射。下列片段假设已在 `motors` 中定义同名速度轴并打开总线。省略的几何、遥控和控制参数由配置器补齐。修改 JSON 后需要重新生成四个托管文件，不能只运行 CMake。

```json
{
  "chassis": {
    "wheel_distance_mm": 353.88,
    "wheel_radius_mm": 76,
    "v_max_m_s": 3.42,
    "w_max_rad_s": 3,
    "wheel_max_rad_s": 45,
    "heading": true,
    "wheels": [
      {"axis": "wheel_1", "direction": 1},
      {"axis": "wheel_2", "direction": 1},
      {"axis": "wheel_3", "direction": 1},
      {"axis": "wheel_4", "direction": 1}
    ]
  },
  "remote": {"swa": 7, "right_y": 3, "right_y_mid": 1016, "right_y_dir": 1,
             "angle_scale": 247.168263, "dead_zone": 15, "timeout_ms": 100}
}
```

## 几何与轮序

轮心绕同一中心对称分布，滚动方向与平移轴夹角为 π/4。用卡尺或卷尺测量轮子外径和**轮心间距**。若四个轮心构成正方形，半径 `r = 外径 / 2`，旋转力臂 `L = 对角轮心距 / 2 = 相邻轮心距 / √2`。界面用 mm，解算内部换为 m。非正方形和麦克纳姆布局需另核逆解。

| 原工程轮序 | 默认接收 ID | 正 X | 正 Y | 正旋转 |
| --- | --- | --- | --- | --- |
| Motor[0] / 轮 1 | 0x201 | + | + | + |
| Motor[1] / 轮 2 | 0x202 | − | + | + |
| Motor[2] / 轮 3 | 0x203 | − | − | + |
| Motor[3] / 轮 4 | 0x204 | + | − | + |

每行取前两列符号 `sx, sy`，轮端角速度为 `((sx·vx + sy·vy) / √2 + w·L) / r`。先按模长限制平移，再单独限制自转角速度。合成后如任一轮超出轮速上限或对应电机的目标限幅，四轮同比减速。最后乘安装方向。可在主机上单独调用 `chassis_solve()` 检查几何结果，函数不访问硬件。

- 绑定大疆速度 PID、传统达妙速度、达妙一拖四速度或高擎速度模式。输出轴与车轮按直接连接处理。有额外传动时应核对实际轮端和反馈轴之间的比例。大疆的 `gear_ratio` 为转子到输出轴的总减速比，M3508 默认 3591/187，M2006 默认 36，GM6020 默认 1。达妙一拖四的反馈已经是输出轴，减速比只用于力矩换算。
- 原 C620 速度 PID 的输出为 N·m。预设按原装 M3508 的 0.3 N·m/A 和 16384 刻度/20 A 换算到当前电调刻度，Kp 为 819.2，Ki 为 3276.8，Kd 为 0，积分和总输出限幅约为 1638 和 5461。保留框架的 PID 抗饱和逻辑。参数未经实板整定，尤其更换驱动、减速箱、载荷后需重新确认。
- 四轮由 `tsk_chassis_action.c` 独占。手写任务不应同时调用这些轴的解锁和目标接口。其他轴仍按正常流程使用。非主动反馈的电调需要先在主循环按需调用 `motor_probe()` 并确认有效反馈。

## 遥控与航向

接收机 SBUS 信号接 PD2 / UART5 RX，100000 8E2，核对反相与电平。1～16 号通道可重新分配，十项必须互不重复。默认值按原工程实际解包顺序设置。

| 功能 | 通道 | 默认处理 |
| --- | --- | --- |
| 右 X | CH1 | 无功能，仅保留原始值 |
| 左 Y | CH2 | 中值 1025，正向平移 |
| 右 Y | CH3 | 中值 1016，固定航向，约 247.168263 刻度/rad |
| 左 X | CH4 | 中值 1027，反向平移 |
| VRA、VRB | CH5、CH6 | 保留原始值 |
| SWA | CH7 | 高于 1024 使能，低于 1024 关闭 |
| SWB | CH8 | 无功能，仅保留原始值 |
| SWC、SWD | CH9、CH10 | 保留原始值 |

左杆单侧量程 730，圆形死区 15 刻度。右 X 和 SWB 在任何位置都不影响解锁、平移和定角。可单独设置左 X、左 Y、右 Y 的方向和 SWA 的有效档。

HWT101CT TX 接 PE7 / UART7 RX，共地，预先配置为 115200 8N1，建议 100 Hz 同时输出 0x53 与 0x52。静止上电，首次有效航向作为软件零位，关闭 SWA 或重新解锁不会重设零位。底盘偏离零位时，**右 Y 回中或在回中状态下重新使能，底盘会主动转回零位**。

沿用参考工程 `Chassis_Remote_Control()` 的定角分支和 `Chassis_Angle_Loop()` 双环。右 Y 与中值的偏差小于 15 刻度时，目标相对角为 0 rad。其余位置按 `(right_y - right_y_mid) × right_y_dir / angle_scale` 计算。例如默认 CH3 为 1263 时，目标相对角约为 +1 rad。保持杆位不会累加角度。角差按 2π 折返，正旋转时传感器航向减小。默认外环 Kp 1.5、内环 Kp 0.8、航向死区 0.017 rad，旋转上限 3 rad/s。

旧配置可导入。配置器会去掉 `right_x_mid`、`right_x_dir` 和 `swb_dir`，保留已有通道映射及 `heading` 选择。若原先是 `heading: false`，请在接好 HWT101CT 后开启右 Y 定角。关闭定角时，右 Y 也不参与解锁和运动。升级旧工程时需完整导出，增量包不会更新 `2_Device`、`3_Module` 和 `4_Task` 下的代码。

迁移手写任务时，从 `remote_control_t.heading_rad` 读取目标相对角。`turn` 和 `fixed_heading` 已移除。`chassis_heading_step()` 直接接收目标航向、实测航向和 Z 轴角速度，调用方式见 `4_Task/tsk_chassis_action.c`。

## 台架检查

1. 架空车轮，确认机械限位、硬件急停、电调通信超时及电源保护。默认不自动供电。使用较低的速度和 PID 输出限幅。静止上电，先关 SWA。
2. 在调试器查看 `Task_Status()->remote.channels`、`controller`、`remote_online`，有航向模块时还要看 `heading_online`、`heading.yaw_rad`、`heading.gyro_z_rad_s`。确认开关、摇杆回中、Y 轴和航向符号。
3. 确认四路 `motor_online()` 为真。左杆和右 Y 回中，SWA 从关闭切到使能。检查 `chassis_status()->ready`、`armed`、`running` 和 `wheel_rad_s`。先确认右 X、SWB 动作不改变指令，再依次小幅拨动左 X、左 Y 和右 Y，对照 `controller.heading_rad`、`chassis_status()->heading.target_rad` 和各轮 `motor_read_motion()` 实测值。
4. 逐项验证关闭 SWA、SBUS 丢帧/失控/超时（默认 100 ms）、航向任一路超时（50 ms）、单轮反馈中断（50 ms）、控制间隔超时（20 ms）和 CAN 发送失败。底盘撤销授权，通过原电机任务尝试停机，通信恢复不会自动重启。总线断线时无法保证停止帧送达。Bus-Off 要先排故再复位。

主机模拟和交叉编译不能验证真实制动距离、硬件接线、时序、供电和机械安全。
