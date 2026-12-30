/* RC_Chassis_11.2 / 3_Module/Chassis/chassis.cpp (Ricardo) 与
 * 4_Task/tsk_chassis_action.cpp 的 C 移植。1~4 对应原 Motor[0]~Motor[3]。 */
#include "chassis.h"

#include <math.h>
#include <string.h>

#define TAU 6.28318530718f

static float limit(float x, float max)
{
    return fminf(max, fmaxf(-max, x));
}

bool chassis_solve(const chassis_config_t *cfg, chassis_speed_t speed,
                   float wheel_rad_s[CHASSIS_WHEELS])
{
    if (!wheel_rad_s) {
        return false;
    }
    memset(wheel_rad_s, 0, CHASSIS_WHEELS * sizeof(float));
    float x = speed.vx_m_s, y = speed.vy_m_s;
    float norm = sqrtf(x * x + y * y);
    if (!cfg || !isfinite(norm) || !isfinite(speed.w_rad_s) ||
        !isfinite(cfg->wheel_distance_mm) || cfg->wheel_distance_mm <= 0 ||
        !isfinite(cfg->wheel_radius_mm) || cfg->wheel_radius_mm <= 0 ||
        !isfinite(cfg->v_max_m_s) || cfg->v_max_m_s <= 0 ||
        !isfinite(cfg->w_max_rad_s) || cfg->w_max_rad_s <= 0 ||
        !isfinite(cfg->wheel_max_rad_s) || cfg->wheel_max_rad_s <= 0) {
        return false;
    }
    if (norm > cfg->v_max_m_s) {
        x *= cfg->v_max_m_s / norm;
        y *= cfg->v_max_m_s / norm;
    }

    const float c = 0.70710678f;
    float spin = limit(speed.w_rad_s, cfg->w_max_rad_s) * (cfg->wheel_distance_mm * 0.001f);
    float radius = cfg->wheel_radius_mm * 0.001f;
    float wheel[CHASSIS_WHEELS] = {
        ( c * x + c * y + spin) / radius,
        (-c * x + c * y + spin) / radius,
        (-c * x - c * y + spin) / radius,
        ( c * x - c * y + spin) / radius
    };
    float peak = 0.0f;
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        if (!isfinite(wheel[i])) {
            return false;
        }
        peak = fmaxf(peak, fabsf(wheel[i]));
    }
    float scale = peak > cfg->wheel_max_rad_s ? cfg->wheel_max_rad_s / peak : 1.0f;
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        wheel_rad_s[i] = limit(wheel[i] * scale, cfg->wheel_max_rad_s);
    }
    return true;
}

bool chassis_heading_step(const chassis_config_t *cfg, chassis_heading_t *loop,
                          bool fixed, float fixed_rad, float feedforward_rad_s,
                          float yaw_rad, float gyro_z_rad_s, float dt_s, float *w_rad_s)
{
    if (!w_rad_s) {
        return false;
    }
    *w_rad_s = 0;
    if (!loop || !cfg || !isfinite(yaw_rad) || !isfinite(gyro_z_rad_s) ||
        !isfinite(fixed_rad) || !isfinite(feedforward_rad_s) || !isfinite(dt_s) || dt_s < 0 ||
        !isfinite(cfg->angle_kp) || cfg->angle_kp < 0 || !isfinite(cfg->gyro_kp) || cfg->gyro_kp < 0 ||
        !isfinite(cfg->angle_dead_rad) || cfg->angle_dead_rad < 0 ||
        !isfinite(cfg->w_max_rad_s) || cfg->w_max_rad_s <= 0) {
        return false;
    }
    if (!loop->initialized || loop->fixed != fixed) {
        *loop = (chassis_heading_t){.initialized = true, .fixed = fixed, .target_rad = yaw_rad};
    }
    float max = cfg->w_max_rad_s;
    float ff = fixed ? 0.0f : limit(feedforward_rad_s, max);
    loop->target_rad = remainderf(fixed ? fixed_rad : loop->target_rad - ff * dt_s, TAU);
    float error = remainderf(yaw_rad - loop->target_rad, TAU);
    if (!isfinite(error)) {
        return false;
    }
    /* 原双环 Ki、Kd 均为零。沿用外环死区扣除、内外环限幅和负向 Z 轴。 */
    error -= limit(error, cfg->angle_dead_rad);
    loop->reference_rad_s = limit(ff + limit(cfg->angle_kp * error, max), max);
    float correction = limit(cfg->gyro_kp * (loop->reference_rad_s + gyro_z_rad_s), max);
    *w_rad_s = limit(loop->reference_rad_s + correction, max);
    return true;
}
