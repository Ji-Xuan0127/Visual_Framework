#ifndef DM02_DVC_MOTOR_DJI_H
#define DM02_DVC_MOTOR_DJI_H

#include "can_frame.h"
#include <stddef.h>

/* 型号同时决定反馈 ID、分组 ID 和控制量单位。GM6020 电流模式需固件支持。 */
typedef enum {
    DJI_M2006 = 1,       /* C610，±10000 对应 ±10 A */
    DJI_M3508,           /* C620，±16384 对应 ±20 A */
    DJI_GM6020_VOLTAGE,  /* 电压控制刻度 ±25000 */
    DJI_GM6020_CURRENT   /* 电流控制刻度 ±16384 */
} dji_model_t;

typedef struct {
    dji_model_t model;
    uint8_t id;         /* 电调拨码/设置的编号，从 1 开始，不是 CAN ID */
    float gear_ratio;   /* 转子 / 输出轴；0 采用该型号原装减速比 */
} dji_config_t;

typedef struct {
    dji_config_t motor;
    int32_t value;      /* 电调原始控制量，过界时整组构造失败 */
} dji_command_t;

/* 同一帧最多四台。未传入的槽位置零；同组必须一次填完再发，不能逐台发帧。
 * 如 M3508 的 1~4 号共用 0x200，5~8 号共用 0x1FF，分两次调用。 */
bool dji_group_build(const dji_command_t *commands, size_t count, can_frame_t *out);

typedef struct {
    uint16_t encoder;      /* 电机转子单圈绝对刻度 0~8191 */
    int16_t speed_raw;     /* CAN 原始刻度，仅用于协议换算 */
    float position_rad;    /* 输出轴相对首帧的多圈位置 */
    float velocity_rad_s;  /* 输出轴角速度 */
    int16_t current_raw;   /* 不同电调的反馈电流单位不同，保留原始值 */
    uint8_t temperature_c; /* C610 不提供温度，固定为 0 */
    int64_t travel_ticks;  /* 从第一帧开始累计的相对位移，8192 刻度/转 */
    bool initialized;
} dji_feedback_t;

/* 每台电机独立使用一个零初始化的反馈对象。相邻反馈间转子转角须小于半圈。
 * 失联后将 initialized 清零，重新从首帧计算相对位移。 */
bool dji_decode(const dji_config_t *cfg, const can_frame_t *frame, dji_feedback_t *fb);

/* 出厂常见减速比。更换齿轮箱时按实际传动比传参。 */
#define DJI_M3508_RATIO (3591.0f / 187.0f)
#define DJI_M2006_RATIO 36.0f
float dji_position_rad(const dji_feedback_t *fb, float ratio);
float dji_velocity_rad_s(const dji_feedback_t *fb, float ratio);

#endif
