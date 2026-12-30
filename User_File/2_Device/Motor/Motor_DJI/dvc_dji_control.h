#ifndef DM02_DVC_DJI_CONTROL_H
#define DM02_DVC_DJI_CONTROL_H
#include "dvc_motor_dji.h"
#include "alg_pid.h"

/* Pure C610 / C620 / GM6020 电流版共用的物理量控制器。
 * GM6020 电压版继续走 dji_group_build 的原始电压接口。 */
typedef enum { DJI_STOP, DJI_TORQUE, DJI_VELOCITY, DJI_POSITION } dji_control_mode_t;
typedef struct {
    dji_control_mode_t mode;
    float position_rad, velocity_rad_s, torque_nm;
    float ff_velocity_rad_s, ff_torque_nm;
} dji_target_t;

typedef struct {
    dji_config_t motor;
    alg_pure_pid_t position_pid, velocity_pid; /* 位置环输出 rad/s，速度环输出 N·m */
    int32_t encoder_offset;
    float nearest_rad;   /* 0 为多圈，π 为每圈就近转位 */
    float torque_limit_nm;  /* 必须由使用者明确设置正值 */
    dji_feedback_t feedback;
    float position_rad, torque_nm, power_w;
    bool power_valid;
    uint32_t last_rx_ms;
    dji_control_mode_t last_mode;
} dji_control_t;

bool dji_control_online(const dji_control_t *ctrl, uint32_t now_ms);
bool dji_control_update(dji_control_t *ctrl, const can_frame_t *frame, uint32_t rx_ms);
/* 只计算一台的电流刻度。调用方负责使能条件、及时组帧、掉线停机及重新授权。 */
bool dji_control_step(dji_control_t *ctrl, const dji_target_t *target,
                      uint32_t now_ms, float dt_s, dji_command_t *command);
#endif
