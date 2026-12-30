#ifndef DM02_TSK_MOTOR_H
#define DM02_TSK_MOTOR_H

#include "app_options.h"
#include "drv_can.h"
#include "dvc_motor_dji.h"
#include "dvc_motor_dm.h"
#include "dvc_dm_group_control.h"
#include "dvc_motor_ht.h"

typedef enum { MOTOR_DJI, MOTOR_DM, MOTOR_DM_GROUP, MOTOR_HT } motor_kind_t;

/* 名称、地址和模式由配置器写入只读表。PID 和一拖四的历史数据每台独立。 */
typedef struct {
    const char *name;
    can_bus_t bus;
    motor_kind_t kind;
    uint32_t tx_id, rx_id;
    uint8_t period_ms;
    float limit;               /* motor_set_target 接受的绝对值上限 */
    union {
        dji_config_t dji;
        dm_config_t dm;
        ht_config_t ht;
        uint8_t group_id;      /* 达妙一拖四的电机编号，1~8 */
    };
    alg_pid_t *speed_pid;      /* 大疆为 NULL 时发送原始控制刻度 */
    dm_group_control_t *group_ctrl;
    dm_group_mode_t group_mode;
    ht_mode_t ht_mode;
    float speed_limit, current_limit, torque_limit;
} motor_config_t;

typedef struct {
    can_bus_t bus;
    motor_kind_t kind;
    uint8_t number;
    motor_axis_t axes[4];      /* 数组下标为控制槽，AXIS_COUNT 代表空槽 */
} motor_group_t;

typedef struct {
    dji_feedback_t dji;
    dm_feedback_t dm;
    dm_group_feedback_t dm_group;
    ht_feedback_t ht;
    bool ht_fault; /* SDK 部分回包没有故障字段，不能据此清除先前故障 */
} motor_feedback_t;

/* 输出轴角运动量。零位沿用各协议，需校零的机构应由上层建立参考。 */
typedef struct {
    float position_rad;
    float velocity_rad_s;
} motor_motion_t;

#if APP_MOTOR_COUNT
extern const motor_config_t motor_configs[AXIS_COUNT];
#if APP_GROUP_COUNT
extern const motor_group_t motor_groups[APP_GROUP_COUNT];
#endif

/* 只在主循环调用。轴名由配置中的实例名转大写并加 AXIS_ 前缀。
 * 时间参数统一用 timestamp_ms()，与 CAN 接收帧的 TIM5 时间戳保持一致。 */
const motor_feedback_t *motor_feedback_at(motor_axis_t axis);
/* 不分驱动读取最新运动量；离线或轴无效时返回 false 并清零。 */
bool motor_read_motion(motor_axis_t axis, uint32_t now_ms, motor_motion_t *out);
const motor_feedback_t *motor_feedback(void); /* 兼容原示例，返回各类首台的快照 */
bool motor_online(motor_axis_t axis, uint32_t now_ms);
bool motor_armed(motor_axis_t axis);
void motor_on_rx(can_bus_t bus, const can_rx_t *rx);
void motor_tick(uint32_t now_ms);     /* 每毫秒调度一次，不补发过期帧 */
bool motor_probe(motor_axis_t axis);  /* 仅传统达妙和高擎支持主动查询 */

/* 确认反馈有效后再显式解锁。传统达妙还需等待使能反馈。连续 20 ms 未刷新
 * 目标或 50 ms 未收到有效反馈会主动停机，恢复通信后需重新解锁。
 * 大疆速度环目标为输出轴 rad/s，直通模式输入原始刻度。达妙 MIT 和一拖四电流模式
 * 输入力矩 N·m。其他模式按位置 rad、速度 rad/s、力矩 N·m 输入，制动传 0。
 * 位置模式的速度、电流或力矩限制在工程配置中指定。 */
bool motor_arm(motor_axis_t axis, uint32_t now_ms);
bool motor_set_target(motor_axis_t axis, float value, uint32_t now_ms);
void motor_stop(motor_axis_t axis);
#endif

#endif
