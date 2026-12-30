#include "dvc_motor_dm.h"

#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
               FLT_MAX_EXP == 128, "达妙控制帧需要 IEEE 754 单精度浮点数");

/* 传统模式控制 ID 的低八位是 CAN_ID，高位由模式确定。 */
static bool valid_address(const dm_config_t *cfg)
{
    return cfg && cfg->motor_id >= 1u && cfg->motor_id <= 0xFFu &&
           cfg->master_id <= 0x7FFu &&
           (cfg->mode == DM_MODE_MIT || cfg->mode == DM_MODE_POS_VEL ||
            cfg->mode == DM_MODE_VELOCITY || cfg->mode == DM_MODE_EMIT);
}

static bool valid_limits(const dm_config_t *cfg)
{
    return isfinite(cfg->p_max) && cfg->p_max > 0.0f &&
           isfinite(cfg->v_max) && cfg->v_max > 0.0f &&
           isfinite(cfg->t_max) && cfg->t_max > 0.0f;
}

static bool in_range(float value, float lower, float upper)
{
    return isfinite(value) && value >= lower && value <= upper;
}

static void put_le16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

/* 用 memcpy 获取位模式，避免未对齐访问和指针强转引起的别名问题。 */
static void put_le_float(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put_le16(p, (uint16_t)bits);
    put_le16(p + 2, (uint16_t)(bits >> 16));
}

static uint16_t read_be16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] << 8 | p[1]);
}

static int16_t read_be_signed(const uint8_t *p)
{
    int32_t word = read_be16(p);
    return (int16_t)(word >= 0x8000 ? word - 0x10000 : word);
}

bool dm_build_query(const dm_config_t *cfg, can_frame_t *out)
{
    if (!out || !valid_address(cfg)) {
        return false;
    }
    *out = (can_frame_t){.id = 0x7FFu, .len = 8, .data = {0, 0, 0xCC}};
    put_le16(out->data, cfg->motor_id);
    return true;
}

bool dm_build_command(const dm_config_t *cfg, dm_command_t cmd, can_frame_t *out)
{
    if (!out || !valid_address(cfg) || cmd < DM_CMD_CLEAR_ERROR || cmd > DM_CMD_SAVE_ZERO) {
        return false;
    }
    /* 不让错误的量程配置阻碍失能。使能前先确认运动指令所需的量程有效。 */
    if (cmd == DM_CMD_ENABLE &&
        (!valid_limits(cfg) || (cfg->mode == DM_MODE_EMIT &&
                                (!isfinite(cfg->i_max) || cfg->i_max <= 0.0f)))) {
        return false;
    }
    /* 与原驱动一致，特殊命令和常规控制都使用加过模式偏移的发送 ID。 */
    *out = (can_frame_t){.id = cfg->motor_id + (uint32_t)cfg->mode, .len = 8};
    memset(out->data, 0xFF, 7);
    out->data[7] = (uint8_t)cmd;
    return true;
}

/* 沿用原 Basic_Math_Float_To_Int 的两个标定点。零点精确对应 0x7FFF/0x7FF，
 * 正满量程为 0xFFFF/0xFFF。原公式在负满量程给出 -1，必须在转无符号前
 * 限到 0，否则位置会回绕成正满量程，速度和力矩也可能污染相邻字段。 */
static uint16_t encode_signed(float value, float limit, uint16_t full)
{
    const int32_t zero = full / 2;
    float code = value / limit * (float)(full - zero) + (float)zero;
    return code > 0.0f ? (uint16_t)code : 0u;
}

static float decode_signed(uint16_t code, float limit, uint16_t full)
{
    const int32_t zero = full / 2;
    return (float)(code - zero) / (float)(full - zero) * limit;
}

bool dm_build_mit(const dm_config_t *cfg, float position_rad, float velocity_rad_s,
                  float kp, float kd, float torque_nm, can_frame_t *out)
{
    if (!out || !valid_address(cfg) || cfg->mode != DM_MODE_MIT || !valid_limits(cfg) ||
        !in_range(position_rad, -cfg->p_max, cfg->p_max) ||
        !in_range(velocity_rad_s, -cfg->v_max, cfg->v_max) ||
        !in_range(kp, 0.0f, 500.0f) || !in_range(kd, 0.0f, 5.0f) ||
        !in_range(torque_nm, -cfg->t_max, cfg->t_max)) {
        return false;
    }

    uint16_t p = encode_signed(position_rad, cfg->p_max, 0xFFFFu);
    uint16_t v = encode_signed(velocity_rad_s, cfg->v_max, 0xFFFu);
    uint16_t k = (uint16_t)(kp / 500.0f * 4095.0f);
    uint16_t d = (uint16_t)(kd / 5.0f * 4095.0f);
    uint16_t t = encode_signed(torque_nm, cfg->t_max, 0xFFFu);

    /* 16 + 12 + 12 + 12 + 12 位，大端连续排列，第 3、6 号字节各跨两个字段。 */
    can_frame_t frame = {
        .id = cfg->motor_id,
        .len = 8,
        .data = {(uint8_t)(p >> 8), (uint8_t)p, (uint8_t)(v >> 4),
                 (uint8_t)((v << 4) | (k >> 8)), (uint8_t)k, (uint8_t)(d >> 4),
                 (uint8_t)((d << 4) | (t >> 8)), (uint8_t)t}
    };
    /* 极值组合可能恰好编码成特殊命令，绝不能把普通运动请求解释为写零点等动作。 */
    if (p == 0xFFFFu && v == 0xFFFu && k == 0xFFFu && d == 0xFFFu &&
        t >= 0xFFBu && t <= 0xFFEu) {
        return false;
    }
    *out = frame;
    return true;
}

bool dm_build_pos_vel(const dm_config_t *cfg, float position_rad, float speed_limit_rad_s,
                      can_frame_t *out)
{
    if (!out || !valid_address(cfg) || cfg->mode != DM_MODE_POS_VEL || !valid_limits(cfg) ||
        !in_range(position_rad, -cfg->p_max, cfg->p_max) ||
        !in_range(speed_limit_rad_s, 0.0f, cfg->v_max)) {
        return false;
    }
    *out = (can_frame_t){.id = cfg->motor_id + DM_MODE_POS_VEL, .len = 8};
    put_le_float(out->data, position_rad);
    put_le_float(out->data + 4, speed_limit_rad_s);
    return true;
}

bool dm_build_velocity(const dm_config_t *cfg, float velocity_rad_s, can_frame_t *out)
{
    if (!out || !valid_address(cfg) || cfg->mode != DM_MODE_VELOCITY || !valid_limits(cfg) ||
        !in_range(velocity_rad_s, -cfg->v_max, cfg->v_max)) {
        return false;
    }
    *out = (can_frame_t){.id = cfg->motor_id + DM_MODE_VELOCITY, .len = 4};
    put_le_float(out->data, velocity_rad_s);
    return true;
}

bool dm_build_emit(const dm_config_t *cfg, float position_rad, float speed_limit_rad_s,
                   float current_limit_a, can_frame_t *out)
{
    if (!out || !valid_address(cfg) || cfg->mode != DM_MODE_EMIT || !valid_limits(cfg) ||
        !isfinite(cfg->i_max) || cfg->i_max <= 0.0f ||
        !in_range(position_rad, -cfg->p_max, cfg->p_max) ||
        !in_range(speed_limit_rad_s, 0.0f, cfg->v_max) || speed_limit_rad_s > 655.35f ||
        !in_range(current_limit_a, 0.0f, cfg->i_max)) {
        return false;
    }
    *out = (can_frame_t){.id = cfg->motor_id + DM_MODE_EMIT, .len = 8};
    put_le_float(out->data, position_rad);
    /* 两项均为小端无符号整数。速度单位为 0.01 rad/s，电流按满量程的万分比给定。 */
    put_le16(out->data + 4, (uint16_t)(speed_limit_rad_s * 100.0f));
    put_le16(out->data + 6, (uint16_t)(current_limit_a / cfg->i_max * 10000.0f));
    return true;
}

bool dm_decode(const dm_config_t *cfg, const can_frame_t *frame, dm_feedback_t *out)
{
    /* 反馈仅带 CAN_ID 低四位，低四位相同的多台电机必须设置不同的 Master_ID。 */
    if (!out || !frame || !valid_address(cfg) || !valid_limits(cfg) ||
        frame->extended || frame->len != 8 || frame->id != cfg->master_id ||
        (frame->data[0] & 0x0Fu) != (cfg->motor_id & 0x0Fu)) {
        return false;
    }
    const uint8_t *b = frame->data;
    uint16_t p = read_be16(b + 1);
    uint16_t v = read_be16(b + 3) >> 4;
    uint16_t t = read_be16(b + 4) & 0xFFFu;
    *out = (dm_feedback_t){
        .status = (dm_status_t)(b[0] >> 4),
        .position_rad = decode_signed(p, cfg->p_max, 0xFFFFu),
        .velocity_rad_s = decode_signed(v, cfg->v_max, 0xFFFu),
        .torque_nm = decode_signed(t, cfg->t_max, 0xFFFu),
        .mos_temp_c = b[6],
        .rotor_temp_c = b[7]
    };
    return true;
}

bool dm_group_build(uint8_t group, const int32_t raw_current[4], can_frame_t *out)
{
    if (!raw_current || !out || (group != 1 && group != 2)) {
        return false;
    }
    can_frame_t frame = {.id = group == 1 ? 0x3FEu : 0x4FEu, .len = 8};
    for (unsigned i = 0; i < 4; ++i) {
        if (raw_current[i] < -16384 || raw_current[i] > 16384) {
            return false;
        }
        /* 沿用参考工程在 STM32 上的写法，发送小端，接收大端。 */
        put_le16(&frame.data[2 * i], (uint16_t)raw_current[i]);
    }
    *out = frame;
    return true;
}

bool dm_group_decode(uint8_t motor_number, const can_frame_t *frame, dm_group_feedback_t *out)
{
    if (!out || !frame || frame->extended || frame->len != 8 ||
        motor_number < 1 || motor_number > 8 || frame->id != 0x300u + motor_number ||
        read_be16(frame->data) >= 8192u) {
        return false;
    }
    *out = (dm_group_feedback_t){
        .encoder = read_be16(frame->data),
        .position_rad = read_be16(frame->data) * (6.28318530718f / 8192.0f),
        /* 协议速度每刻度为 0.01 rpm，已是输出轴，无需再除以减速比。 */
        .velocity_rad_s = read_be_signed(frame->data + 2) * (6.28318530718f / 6000.0f),
        .current_ma = read_be_signed(frame->data + 4),
        .rotor_temp_c = frame->data[6],
        .mos_temp_c = frame->data[7]
    };
    return true;
}
