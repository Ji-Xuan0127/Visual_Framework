#ifndef DM02_MOTOR_HT_H
#define DM02_MOTOR_HT_H

#include "can_frame.h"

/* 高擎 HTDW 经典 CAN，沿用 HT_Motor_Try 的站号、帧格式和输出轴单位。
 * 按电机铭牌及驱动固件选择，SDK 的两种标定使用不同力矩系数。 */
typedef enum {
    HT_4530 = 1,  /* HTDW-4530-02-CNE，约 4.189 rad/s，2 N·m */
    HT_5036       /* HTDW-5036-02-CNE，约 5.236 rad/s，6 N·m */
} ht_model_t;

typedef enum {
    HT_SDK_217 = 1,
    HT_SDK_217_8353,
    HT_S2
} ht_protocol_t;

typedef struct {
    ht_model_t model;
    ht_protocol_t protocol;
    uint8_t id;  /* 单机站号 1~126。SDK 站号 2 应答 ID 为 0x200，避免与大疆同线。 */
} ht_config_t;

typedef enum {
    HT_BRAKE = 1,       /* 主动制动，自由停止另用 ht_stop() */
    HT_TORQUE,          /* 只用 torque_nm */
    HT_VELOCITY,        /* 只用 velocity_rad_s */
    HT_POSITION,        /* 只用 position_rad，采用驱动器默认限制 */
    HT_POSITION_LIMIT   /* 目标位置 + 正的速度上限和力矩上限 */
} ht_mode_t;

typedef struct {
    ht_mode_t mode;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
} ht_command_t;

typedef struct {
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    uint8_t fault;        /* 原始故障码，仅在 has_fault_code 为真时有效 */
    bool has_fault_code;  /* SDK 的 27 01 应答不含故障码，不能用于解除故障 */
} ht_feedback_t;

bool ht_config_valid(const ht_config_t *cfg);

/* 以下函数只处理协议，成功才更新输出。总线选择、超时和使能由调用者管理。
 * SDK 控制后需要单独查询，S2 的控制帧已带查询。查询和 S2 控制均需扩展帧。 */
bool ht_query(const ht_config_t *cfg, can_frame_t *frame);
bool ht_stop(const ht_config_t *cfg, can_frame_t *frame);

/* 超出额定速度、力矩或位置编码范围时返回 false。此时丢弃旧指令，
 * 由上层调用 ht_stop() 生成自由停止帧并发送，不能接着发上一帧。 */
bool ht_encode(const ht_config_t *cfg, const ht_command_t *cmd, can_frame_t *frame);
bool ht_decode(const ht_config_t *cfg, const can_frame_t *frame, ht_feedback_t *fb);

#endif
