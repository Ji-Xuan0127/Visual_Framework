/* dm02_test_pure / dvc_dji_control · C11 */
#include "dvc_dji_control.h"
#include "alg_basic.h"

typedef struct {
    float ratio, rotor_nm_per_amp, raw_per_amp;
    int32_t raw_max;
} scale_t;

static bool scale(dji_config_t cfg, scale_t *s)
{
    if (cfg.id == 0 || cfg.id > 8) return false;
    switch (cfg.model) {
    case DJI_M2006:
        *s = (scale_t){DJI_M2006_RATIO, 0.18f/DJI_M2006_RATIO, 10000.0f/10, 10000};
        break;
    case DJI_M3508:
        *s = (scale_t){DJI_M3508_RATIO, 0.3f/DJI_M3508_RATIO, 16384.0f/20, 16384};
        break;
    case DJI_GM6020_CURRENT:
        if (cfg.id > 7) return false;
        *s = (scale_t){1, 0.741f, 16384.0f/3, 16384};
        break;
    default: return false;
    }
    if (cfg.gear_ratio != 0) s->ratio = cfg.gear_ratio;
    return isfinite(s->ratio) && s->ratio >= 0.0001f;
}

static void reset(dji_control_t *c)
{
    alg_pure_pid_reset(&c->position_pid);
    alg_pure_pid_reset(&c->velocity_pid);
    c->last_mode = DJI_STOP;
}

bool dji_control_online(const dji_control_t *c, uint32_t now_ms)
{
    return c && c->feedback.initialized && (uint32_t)(now_ms - c->last_rx_ms) < 100u;
}

static float estimate_power(dji_model_t model, float torque, float omega)
{
    if (model == DJI_M3508)
        return 1.153229469f * torque*omega + 0.00003165415f * omega*omega +
               683.780257f * torque*torque + 0.826704116f;
    if (model == DJI_GM6020_CURRENT)
        return 0.580778037f * torque*omega + 0.00049579444f * omega*omega +
               27.173799f * torque*torque + 0.933489438f;
    return 0;
}

bool dji_control_update(dji_control_t *c, const can_frame_t *frame, uint32_t rx_ms)
{
    scale_t s;
    if (!c || !scale(c->motor, &s)) return false;
    /* Pure 从编码器绝对零点开始计圈。原 dji_decode 的首帧相对位置语义保持不变。 */
    bool first = !dji_control_online(c, rx_ms);
    dji_feedback_t fb = first ? (dji_feedback_t){0} : c->feedback;
    if (!dji_decode(&c->motor, frame, &fb)) return false;
    if (first) {
        reset(c);
        fb.travel_ticks = fb.encoder > 4096u ? (int32_t)fb.encoder - 8192 : (int32_t)fb.encoder;
        fb.position_rad = dji_position_rad(&fb, s.ratio);
    }
    const float torque = fb.current_raw / s.raw_per_amp * s.rotor_nm_per_amp;
    float position = fb.position_rad + (float)c->encoder_offset * (ALG_TAU/8192.0f) / s.ratio;
    float watts = estimate_power(c->motor.model, torque, fb.velocity_rad_s * s.ratio);
    if (!isfinite(position) || !isfinite(watts) || !isfinite(torque * s.ratio)) return false;
    c->feedback = fb;
    c->position_rad = position;
    c->torque_nm = torque * s.ratio;
    c->power_w = watts;
    c->power_valid = c->motor.model != DJI_M2006;
    c->last_rx_ms = rx_ms;
    return true;
}

bool dji_control_step(dji_control_t *c, const dji_target_t *t, uint32_t now, float dt, dji_command_t *cmd)
{
    if (cmd) *cmd = (dji_command_t){0};
    if (!c) return false;
    if (cmd) cmd->motor = c->motor;
    scale_t s;
    if (!dji_control_online(c, now)) {
        c->feedback.initialized = false;
        c->power_valid = false;
        goto stop;
    }
    if (!cmd || !t || !scale(c->motor, &s) || !isfinite(dt) || dt <= 0 ||
        t->mode < DJI_TORQUE || t->mode > DJI_POSITION ||
        !isfinite(c->torque_limit_nm) || c->torque_limit_nm <= 0) goto stop;
    if (t->mode != c->last_mode) reset(c);
    float omega = t->velocity_rad_s;
    float torque = t->torque_nm;
    if (t->mode == DJI_POSITION) {
        float target = t->position_rad;
        float period = 2*c->nearest_rad;
        if (!isfinite(period) || period < 0) goto stop;
        if (period > 0) target = c->position_rad + remainderf(target - c->position_rad, period);
        if (!alg_pure_pid_step(&c->position_pid, target, c->position_rad, dt, &omega)) goto stop;
    }
    if (t->mode != DJI_TORQUE &&
        !alg_pure_pid_step(&c->velocity_pid, omega + t->ff_velocity_rad_s,
                           c->feedback.velocity_rad_s, dt, &torque)) goto stop;
    torque += t->ff_torque_nm;
    if (!isfinite(torque)) goto stop;
    float raw = alg_clamp(torque, -c->torque_limit_nm, c->torque_limit_nm) /
                (s.ratio * s.rotor_nm_per_amp) * s.raw_per_amp;
    if (!isfinite(raw)) goto stop;
    cmd->value = (int32_t)alg_clamp(raw, -(float)s.raw_max, (float)s.raw_max);
    c->last_mode = t->mode;
    return true;

stop:
    reset(c);
    return false;
}
