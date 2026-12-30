#include "dvc_motor_dji.h"

#include <math.h>

#define TAU 6.28318530718f

static bool valid(const dji_config_t *cfg)
{
    if (!cfg || cfg->id == 0u) {
        return false;
    }
    switch (cfg->model) {
    case DJI_M2006:
    case DJI_M3508:
        return cfg->id <= 8u;
    case DJI_GM6020_VOLTAGE:
    case DJI_GM6020_CURRENT:
        return cfg->id <= 7u;
    default:
        return false;
    }
}

static bool is_gimbal(dji_model_t model)
{
    return model == DJI_GM6020_VOLTAGE || model == DJI_GM6020_CURRENT;
}

static uint32_t group_id(dji_config_t cfg)
{
    if (cfg.model == DJI_GM6020_CURRENT) {
        return cfg.id <= 4u ? 0x1FEu : 0x2FEu;
    }
    if (cfg.model == DJI_GM6020_VOLTAGE) {
        return cfg.id <= 4u ? 0x1FFu : 0x2FFu;
    }
    return cfg.id <= 4u ? 0x200u : 0x1FFu;
}

bool dji_group_build(const dji_command_t *commands, size_t count, can_frame_t *out)
{
    if (!commands || !out || count == 0u || count > 4u) {
        return false;
    }
    can_frame_t frame = {.len = 8};
    unsigned occupied = 0;
    for (size_t i = 0; i < count; ++i) {
        dji_config_t cfg = commands[i].motor;
        if (!valid(&cfg)) {
            return false;
        }
        /* 0x1FF 同时用于 C6 系列高组和云台低组，禁止把两种接线方案混为一帧。 */
        if (i != 0 && (group_id(cfg) != frame.id ||
                       is_gimbal(cfg.model) != is_gimbal(commands[0].motor.model))) {
            return false;
        }
        frame.id = group_id(cfg);
        unsigned slot = (cfg.id - 1u) % 4u;
        int32_t limit = cfg.model == DJI_M2006 ? 10000 :
                        cfg.model == DJI_GM6020_VOLTAGE ? 25000 : 16384;
        if ((occupied & (1u << slot)) || commands[i].value < -limit || commands[i].value > limit) {
            return false;
        }
        occupied |= 1u << slot;
        uint16_t word = (uint16_t)commands[i].value;
        frame.data[2u * slot] = (uint8_t)(word >> 8);
        frame.data[2u * slot + 1u] = (uint8_t)word;
    }
    *out = frame;
    return true;
}

static int16_t signed_be(const uint8_t *data)
{
    int32_t value = ((int32_t)data[0] << 8) | data[1];
    return (int16_t)(value >= 32768 ? value - 65536 : value);
}

bool dji_decode(const dji_config_t *cfg, const can_frame_t *frame, dji_feedback_t *fb)
{
    if (!valid(cfg) || !frame || !fb || frame->extended || frame->len != 8u ||
        frame->id != (is_gimbal(cfg->model) ? 0x204u : 0x200u) + cfg->id) {
        return false;
    }
    const uint8_t *b = frame->data;
    float ratio = cfg->gear_ratio;
    if (ratio == 0.0f) {
        ratio = cfg->model == DJI_M3508 ? DJI_M3508_RATIO :
                cfg->model == DJI_M2006 ? DJI_M2006_RATIO : 1.0f;
    }
    if (!isfinite(ratio) || ratio < 0.0001f) {
        return false;
    }
    uint16_t encoder = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    if (encoder >= 8192u) {
        return false;
    }
    if (!fb->initialized) {
        fb->travel_ticks = 0;
        fb->initialized = true;
    } else {
        /* 例如 8190 -> 2 是正转 4 个刻度。只累加相邻差值，消除零点跳变。 */
        int32_t delta = (int32_t)encoder - fb->encoder;
        if (delta > 4096) {
            delta -= 8192;
        } else if (delta < -4096) {
            delta += 8192;
        }
        fb->travel_ticks += delta;
    }
    fb->encoder = encoder;
    fb->speed_raw = signed_be(b + 2);
    fb->position_rad = dji_position_rad(fb, ratio);
    fb->velocity_rad_s = dji_velocity_rad_s(fb, ratio);
    fb->current_raw = signed_be(b + 4);
    fb->temperature_c = cfg->model == DJI_M2006 ? 0 : b[6];
    return true;
}

float dji_position_rad(const dji_feedback_t *fb, float ratio)
{
    if (!fb || !fb->initialized || !isfinite(ratio) || ratio <= 0.0f) {
        return NAN;
    }
    return (float)fb->travel_ticks * (TAU / 8192.0f) / ratio;
}

float dji_velocity_rad_s(const dji_feedback_t *fb, float ratio)
{
    if (!fb || !fb->initialized || !isfinite(ratio) || ratio <= 0.0f) {
        return NAN;
    }
    return (float)fb->speed_raw * (TAU / 60.0f) / ratio;
}
