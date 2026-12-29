#ifndef DM02_TSK_MOTOR_H
#define DM02_TSK_MOTOR_H

#include "drv_can.h"
#include "dvc_motor_dji.h"
#include "dvc_motor_dm.h"
#include "dvc_motor_ht.h"

/* 示例为三路各接一台。这里只管理已登记的电机，新增电机时同步调整反馈路由与分组。 */
typedef enum { AXIS_DJI, AXIS_DM, AXIS_HT, AXIS_COUNT } motor_axis_t;

typedef struct {
    dji_feedback_t dji;
    dm_feedback_t dm;
    ht_feedback_t ht;
    bool ht_fault; /* SDK 的部分回包没有故障字段，不能用这类包清除先前的故障 */
} motor_feedback_t;

/* now_ms 统一使用 timestamp_ms()，与 CAN 接收帧的 TIM5 时间戳保持一致。 */
const motor_feedback_t *motor_feedback(void);
bool motor_online(motor_axis_t axis, uint32_t now_ms);
bool motor_armed(motor_axis_t axis);

/* 以下函数只在主循环调用。上电仅接收，查询也须由应用主动发起。 */
void motor_on_rx(can_bus_t bus, const can_rx_t *rx);
void motor_tick(uint32_t now_ms);  /* 每毫秒调用，驱动周期控制与超时保护 */
bool motor_probe(motor_axis_t axis); /* 达妙、高擎请求一次状态，大疆自动上报 */

/* 先确认机械安全及反馈有效，再显式解锁。达妙还需等使能反馈。
 * 解锁后每 1~10 ms 刷新一次目标，连续 20 ms 未刷新会主动停机并取消解锁。
 * 大疆目标为转子 rpm，达妙为 MIT 前馈力矩 N·m，高擎为输出轴速度 rad/s。
 * 以下接口只演示三种常用模式，其他模式请使用 2_Device/Motor 下的协议接口。 */
bool motor_arm(motor_axis_t axis, uint32_t now_ms);
bool motor_set_target(motor_axis_t axis, float value, uint32_t now_ms);
void motor_stop(motor_axis_t axis); /* 立刻取消授权，由接下来的周期发送停止帧 */

#endif
