#ifndef DM02_MOTOR_DM_H
#define DM02_MOTOR_DM_H

#include "can_frame.h"

/*
 * 达妙经典 CAN 协议。由 Basic_Framework 的 dvc_motor_dm.cpp 改写为 C。
 * 原驱动 USTC-RoboWalker (c) 2023。这里只组帧、解帧，不自动清错或使能。
 * 构造失败时不改写输出，调用者必须检查返回值，避免误发上一周期的命令。
 * 发送运动指令前，应用层需同时检查反馈时效、使能状态和机械安全范围。
 */
typedef enum {
    DM_MODE_MIT      = 0x000, /* 位置、速度、刚度、阻尼、前馈力矩 */
    DM_MODE_POS_VEL  = 0x100, /* 位置目标和速度上限 */
    DM_MODE_VELOCITY = 0x200, /* 速度目标 */
    DM_MODE_EMIT     = 0x300  /* 力位混合，位置目标和速度、电流上限 */
} dm_mode_t;

typedef struct {
    uint16_t motor_id;  /* 上位机 CAN_ID，1~255，不含模式偏移 */
    uint16_t master_id; /* 上位机 Master_ID，反馈标准帧 ID，允许为 0 */
    dm_mode_t mode;     /* 必须与电机固件当前模式一致，改此字段不会更新电机参数 */
    float p_max;        /* PMAX，rad */
    float v_max;        /* VMAX，rad/s */
    float t_max;        /* TMAX，N·m */
    float i_max;        /* 满量程电流，A，力位混合模式使用 */
} dm_config_t;

/* 沿用 Basic_Framework 的 J4310 示例量程，接入时用实际驱动参数逐项核对。 */
#define DM_J4310_CONFIG(id_, master_, mode_)                              \
    { .motor_id = (id_), .master_id = (master_), .mode = (mode_),         \
      .p_max = 12.5f, .v_max = 25.0f, .t_max = 10.0f, .i_max = 10.261194f }

typedef enum {
    DM_CMD_CLEAR_ERROR = 0xFB, /* 排除故障原因后单次发送 */
    DM_CMD_ENABLE      = 0xFC,
    DM_CMD_DISABLE     = 0xFD,
    DM_CMD_SAVE_ZERO   = 0xFE  /* 会改写电机零点，只在专门的标定流程中使用 */
} dm_command_t;

typedef enum {
    DM_STATUS_DISABLED          = 0x0, /* 失能 */
    DM_STATUS_ENABLED           = 0x1, /* 使能 */
    DM_STATUS_OVERVOLTAGE       = 0x8, /* 过压 */
    DM_STATUS_UNDERVOLTAGE      = 0x9, /* 欠压 */
    DM_STATUS_OVERCURRENT       = 0xA, /* 过流 */
    DM_STATUS_MOS_OVERTEMP      = 0xB, /* 功率管过温 */
    DM_STATUS_ROTOR_OVERTEMP    = 0xC, /* 电机过温 */
    DM_STATUS_COMMUNICATION_LOST = 0xD, /* 通信丢失 */
    DM_STATUS_OVERLOAD          = 0xE  /* 过载 */
} dm_status_t;

typedef struct {
    dm_status_t status; /* 保留未定义状态码，只有 DM_STATUS_ENABLED 表示可以接受控制 */
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    uint8_t mos_temp_c;
    uint8_t rotor_temp_c;
} dm_feedback_t;

/* 各模式共用。query 仅请求反馈，使用支持 0x7FF / 0xCC 的固件。 */
bool dm_build_query(const dm_config_t *cfg, can_frame_t *out);
bool dm_build_command(const dm_config_t *cfg, dm_command_t cmd, can_frame_t *out);
bool dm_decode(const dm_config_t *cfg, const can_frame_t *frame, dm_feedback_t *out);

/* 数值越界、非有限值、控制模式不一致时拒绝组帧。kp 范围 0~500，kd 范围 0~5。 */
bool dm_build_mit(const dm_config_t *cfg, float position_rad, float velocity_rad_s,
                  float kp, float kd, float torque_nm, can_frame_t *out);
bool dm_build_pos_vel(const dm_config_t *cfg, float position_rad, float speed_limit_rad_s,
                      can_frame_t *out);
bool dm_build_velocity(const dm_config_t *cfg, float velocity_rad_s, can_frame_t *out);
bool dm_build_emit(const dm_config_t *cfg, float position_rad, float speed_limit_rad_s,
                   float current_limit_a, can_frame_t *out);

/*
 * 一拖四使用 Basic_Framework 的独立协议，不能与上面的传统模式混用。
 * group=1 对应电机 1~4，group=2 对应电机 5~8。按电机号递增填满四个电流刻度，
 * 每项 -16384~16384，未接电机填 0。满刻度电流由电调决定。
 */
bool dm_group_build(uint8_t group, const int32_t raw_current[4], can_frame_t *out);

typedef struct {
    uint16_t encoder; /* 0~8191，单圈原始值 */
    float position_rad;   /* 解码时为单圈；任务层使用控制器累计的多圈值 */
    float velocity_rad_s; /* 输出轴角速度 */
    int16_t current_ma;
    uint8_t rotor_temp_c;
    uint8_t mos_temp_c;
} dm_group_feedback_t;

/* motor_number 为 1~8，反馈标准帧 ID 为 0x301~0x308。 */
bool dm_group_decode(uint8_t motor_number, const can_frame_t *frame, dm_group_feedback_t *out);

#endif
