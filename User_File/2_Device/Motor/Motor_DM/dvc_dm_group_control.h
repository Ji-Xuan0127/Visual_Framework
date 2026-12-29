#ifndef DM02_DVC_DM_GROUP_CONTROL_H
#define DM02_DVC_DM_GROUP_CONTROL_H

#include "alg_pid.h"
#include "dvc_motor_dm.h"

/* 移植自 Basic_Framework 的 Class_Motor_DM_1_To_4，USTC-RoboWalker (c) 2023。 */
typedef enum {
    DM_GROUP_STOP = 0,
    DM_GROUP_CURRENT,  /* 沿用原接口，输入输出轴目标力矩，直接换成电流刻度 */
    DM_GROUP_VELOCITY, /* 速度环输出力矩 */
    DM_GROUP_POSITION  /* 位置环输出速度，速度环再输出力矩 */
} dm_group_mode_t;

typedef struct {
    dm_group_mode_t mode;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    /* 每次调用只读取本次前馈量，未使用的字段置零。 */
    float ff_velocity_rad_s;
    float ff_torque_nm;
} dm_group_target_t;

typedef struct {
    float gear_ratio;       /* 减速比。原协议的编码器与转速已经是输出轴数据 */
    float torque_per_amp;   /* 电机力矩常数，N·m/A，未乘减速比 */
    float full_current_a;   /* 16384 刻度对应的电流，A */
    int32_t encoder_offset; /* 叠加到编码器读数的偏移量，单位为刻度 */
    float nearest_rad;      /* 0 为多圈绝对目标，π 表示以 2π 为周期就近转位 */
    alg_pid_t position_pid; /* 输出限幅单位为 rad/s */
    alg_pid_t velocity_pid; /* 输出限幅单位为 N·m */

    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    int64_t total_ticks;
    uint16_t previous_encoder;
    uint32_t last_rx_ms;
    bool has_feedback;
    dm_group_mode_t last_mode;
} dm_group_control_t;

/* 原工程按额定力矩/额定电流估算力矩常数。使用前请核对电调，另行配置两个 PID。 */
#define DM_GROUP_J4310_CONTROL \
    { .gear_ratio = 10.0f, .torque_per_amp = 0.12f, .full_current_a = 10.261194f }

/* 每台电机单独维护一个实例。每次 dm_group_decode 成功后按接收顺序传入。 */
bool dm_group_update(dm_group_control_t *ctrl, const dm_group_feedback_t *fb, uint32_t rx_ms);
bool dm_group_online(const dm_group_control_t *ctrl, uint32_t now_ms);

/* 每周期计算一台电机的电流刻度，填入 dm_group_build 所需的数组。
 * 失联、停止或计算失败时返回 false 并清零该槽，仍需发送整组指令。
 * 断线后圈数不可恢复，重新给出位置目标前应由应用确认零位与解锁条件。 */
bool dm_group_step(dm_group_control_t *ctrl, const dm_group_target_t *target,
                   uint32_t now_ms, float dt_s, int32_t *raw_current);

#endif
