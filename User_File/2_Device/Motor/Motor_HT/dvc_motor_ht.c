#include "dvc_motor_ht.h"

#include <math.h>
#include <stddef.h>

/* 输出轴转一圈为 10000，转速 1 圈/秒为 4000。各物理量都是小端有符号数。 */
#define HT_TAU          6.28318530718f
#define POSITION_SCALE  (10000.0f / HT_TAU)
#define VELOCITY_SCALE  (4000.0f / HT_TAU)
#define S2_QUERY_STATE  0x0eu

bool ht_config_valid(const ht_config_t *cfg)
{
    return cfg != NULL && cfg->id >= 1u && cfg->id <= 126u &&
           (cfg->model == HT_4530 || cfg->model == HT_5036) &&
           (cfg->protocol == HT_SDK_217 || cfg->protocol == HT_SDK_217_8353 ||
            cfg->protocol == HT_S2);
}

/* 力矩从 N·m 转为协议原始值的倍率。S2 每单位 0.01 N·m，SDK 要除以 k。 */
static float torque_scale(const ht_config_t *cfg)
{
    if (cfg->protocol == HT_S2) {
        return 100.0f;
    }
    const bool is_8353 = cfg->protocol == HT_SDK_217_8353;
    const float k = cfg->model == HT_4530 ? (is_8353 ? 0.64f : 0.62f)
                                          : (is_8353 ? 0.70f : 0.67f);
    return 100.0f / k;
}

static float read_i16_le(const uint8_t *p)
{
    const int32_t raw = p[0] | ((int32_t)p[1] << 8);
    return (float)(raw >= 32768 ? raw - 65536 : raw);
}

/* 调用前已检查范围。负值先转为无符号数，再逐字节取出补码。 */
static void write_i16_le(uint8_t *p, float raw)
{
    const uint16_t value = (uint16_t)lroundf(raw);
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

bool ht_query(const ht_config_t *cfg, can_frame_t *frame)
{
    if (!ht_config_valid(cfg) || frame == NULL) {
        return false;
    }
    const bool s2 = cfg->protocol == HT_S2;
    *frame = (can_frame_t){
        .id = (s2 ? 0x18000u : 0x8000u) | cfg->id,
        .extended = true,
        .len = 2,
        .data = {s2 ? 0x00 : 0x17, s2 ? S2_QUERY_STATE : 0x01}
    };
    return true;
}

/* S2 用扩展帧，第二个字节固定附带状态查询。SDK 用站号作标准帧 ID。 */
static can_frame_t command_frame(const ht_config_t *cfg)
{
    const bool s2 = cfg->protocol == HT_S2;
    return (can_frame_t){
        .id = (s2 ? 0x18000u : 0u) | cfg->id,
        .extended = s2,
        .data = {0, s2 ? S2_QUERY_STATE : 0}
    };
}

bool ht_stop(const ht_config_t *cfg, can_frame_t *frame)
{
    if (!ht_config_valid(cfg) || frame == NULL) {
        return false;
    }
    *frame = command_frame(cfg);
    frame->data[0] = 0x01;
    frame->len = cfg->protocol == HT_S2 ? 2 : 3;
    return true;
}

static bool in_range(float value, float low, float high)
{
    return isfinite(value) && value >= low && value <= high;
}

bool ht_encode(const ht_config_t *cfg, const ht_command_t *cmd, can_frame_t *frame)
{
    if (!ht_config_valid(cfg) || cmd == NULL || frame == NULL) {
        return false;
    }
    const bool s2 = cfg->protocol == HT_S2;
    const float max_torque = cfg->model == HT_4530 ? 2.0f : 6.0f;
    const float max_speed = (cfg->model == HT_4530 ? 40.0f : 50.0f) * HT_TAU / 60.0f;
    can_frame_t out = command_frame(cfg);
    uint8_t *d = out.data;

    switch (cmd->mode) {
    case HT_BRAKE:
        d[0] = s2 ? 0x18 : 0x01;
        if (!s2) {
            d[2] = 0x0f;
        }
        out.len = s2 ? 2 : 3;
        break;

    case HT_TORQUE:
        if (!in_range(cmd->torque_nm, -max_torque, max_torque)) {
            return false;
        }
        d[0] = s2 ? 0x1b : 0x05;
        d[1] = s2 ? S2_QUERY_STATE : 0x13;
        write_i16_le(d + 2, cmd->torque_nm * torque_scale(cfg));
        out.len = 4;
        break;

    case HT_VELOCITY:
        if (!in_range(cmd->velocity_rad_s, -max_speed, max_speed)) {
            return false;
        }
        if (s2) {
            d[0] = 0x1c;
        } else {
            d[0] = d[1] = 0x07;
            d[3] = d[7] = 0x80;  /* SDK 用 0x8000 表示不指定位置和力矩上限 */
        }
        write_i16_le(d + (s2 ? 2 : 4), cmd->velocity_rad_s * VELOCITY_SCALE);
        out.len = s2 ? 4 : 8;
        break;

    case HT_POSITION:
    case HT_POSITION_LIMIT: {
        const float position = cmd->position_rad * POSITION_SCALE;
        /* 留出保留值和取整余量，避免目标回绕至反向。 */
        if (!in_range(position, -32760.0f, 32760.0f)) {
            return false;
        }
        if (cmd->mode == HT_POSITION) {
            if (s2) {
                d[0] = 0x1d;
            } else {
                d[0] = d[1] = 0x07;
                d[7] = 0x80;
            }
            write_i16_le(d + 2, position);
            out.len = s2 ? 4 : 8;
            break;
        }
        if (!in_range(cmd->velocity_rad_s, 1.0f / VELOCITY_SCALE, max_speed) ||
            !in_range(cmd->torque_nm, 0.01f, max_torque)) {
            return false;
        }
        /* SDK 顺序为速度、力矩、位置，S2 顺序为位置、速度、力矩。 */
        d[0] = s2 ? 0x1f : 0x07;
        d[1] = s2 ? S2_QUERY_STATE : 0x35;
        write_i16_le(d + (s2 ? 2 : 6), position);
        write_i16_le(d + (s2 ? 4 : 2), cmd->velocity_rad_s * VELOCITY_SCALE);
        write_i16_le(d + (s2 ? 6 : 4), cmd->torque_nm * torque_scale(cfg));
        out.len = 8;
        break;
    }
    default:
        return false;
    }
    *frame = out;
    return true;
}

bool ht_decode(const ht_config_t *cfg, const can_frame_t *frame, ht_feedback_t *fb)
{
    if (!ht_config_valid(cfg) || frame == NULL || frame->len != 8 || fb == NULL) {
        return false;
    }
    const bool s2 = cfg->protocol == HT_S2;
    const uint32_t id = (s2 ? 0x10000u : 0u) | ((uint32_t)cfg->id << 8);
    /* 与 HT_Motor_Try 一致，SDK 低站号兼容标准和扩展帧。 */
    if (frame->id != id || (id > 0x7ffu && !frame->extended)) {
        return false;
    }
    const uint8_t *d = frame->data;
    const bool sdk_read = !s2 && d[0] == 0x27;
    if ((s2 && d[0] != S2_QUERY_STATE) || (sdk_read && d[1] != 0x01)) {
        return false;
    }
    /* SDK 有两种回复，27 01 仅返回运动数据，另一种前两字节为模式和故障。 */
    *fb = (ht_feedback_t){
        .position_rad = read_i16_le(d + 2) / POSITION_SCALE,
        .velocity_rad_s = read_i16_le(d + 4) / VELOCITY_SCALE,
        .torque_nm = read_i16_le(d + 6) / torque_scale(cfg),
        .fault = sdk_read ? 0 : d[1],
        .has_fault_code = !sdk_read
    };
    return true;
}
