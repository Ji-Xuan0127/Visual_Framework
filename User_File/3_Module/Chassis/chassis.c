/* RC_Chassis_11.2 / 3_Module/Chassis/chassis.cpp (Ricardo) 与
 * 4_Task/tsk_chassis_action.cpp 的 C 移植。按轮位投影矩阵统一处理各布局。 */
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
    return chassis_solve_motion(cfg, &speed, wheel_rad_s);
}

bool chassis_solve_motion(const chassis_config_t *cfg, chassis_speed_t *speed,
                          float wheel_rad_s[CHASSIS_WHEELS])
{
    if (!wheel_rad_s) return false;
    memset(wheel_rad_s, 0, CHASSIS_WHEELS * sizeof(float));
    if (!speed) return false;
    float x = speed->vx_m_s, y = speed->vy_m_s;
    float norm = sqrtf(x * x + y * y);
    if (!cfg || !isfinite(norm) || !isfinite(speed->w_rad_s) ||
        (!cfg->individual_arms && (!isfinite(cfg->wheel_distance_mm) || cfg->wheel_distance_mm <= 0)) ||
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

    float w = limit(speed->w_rad_s, cfg->w_max_rad_s);
    float wheel[CHASSIS_WHEELS];
    float peak = 0.0f;
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        const chassis_wheel_t *row = &cfg->wheels[i];
        float arm = cfg->individual_arms ? row->arm_mm : cfg->wheel_distance_mm;
        float radius = row->radius_mm == 0.0f ? cfg->wheel_radius_mm : row->radius_mm;
        if (!isfinite(radius) || radius <= 0 || (row->kx == 0 && row->ky == 0)) return false;
#if APP_CHASSIS_DEFAULT
        /* 保持原车 353.88 mm 的单精度舍入顺序。 */
        arm = arm == 353.88f ? 0.35388f : arm / 1000.0f;
        radius /= 1000.0f;
#else
        arm *= 0.001f;
        radius *= 0.001f;
#endif
        wheel[i] = (row->kx * x + row->ky * y + arm * w) / radius;
        if (!isfinite(wheel[i])) {
            return false;
        }
        peak = fmaxf(peak, fabsf(wheel[i]));
    }
    float scale = peak > cfg->wheel_max_rad_s ? cfg->wheel_max_rad_s / peak : 1.0f;
    *speed = (chassis_speed_t){x * scale, y * scale, w * scale};
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        wheel_rad_s[i] = limit(wheel[i] * scale, cfg->wheel_max_rad_s);
    }
    return true;
}

static float wrap_angle(float rad)
{
    float angle = remainderf(rad, TAU);
    return angle >= TAU * 0.5f ? angle - TAU : angle;
}

bool chassis_heading_step(const chassis_config_t *cfg, chassis_heading_t *loop,
                          float target_rad, float yaw_rad, float gyro_z_rad_s, float *w_rad_s)
{
    if (!w_rad_s) {
        return false;
    }
    *w_rad_s = 0;
    if (!loop || !cfg || !isfinite(yaw_rad) || !isfinite(gyro_z_rad_s) ||
        !isfinite(target_rad) ||
        !isfinite(cfg->angle_kp) || cfg->angle_kp < 0 || !isfinite(cfg->gyro_kp) || cfg->gyro_kp < 0 ||
        !isfinite(cfg->angle_dead_rad) || cfg->angle_dead_rad < 0 ||
        !isfinite(cfg->w_max_rad_s) || cfg->w_max_rad_s <= 0) {
        return false;
    }
    float max = cfg->w_max_rad_s;
    loop->target_rad = wrap_angle(target_rad);
    float error = wrap_angle(yaw_rad - loop->target_rad);
    if (!isfinite(error)) {
        return false;
    }
    /* 原双环 Ki、Kd 均为零。沿用外环死区扣除、内外环限幅和负向 Z 轴。 */
#if APP_CHASSIS_DEFAULT
    /* 复现 ChassisHeading 设置目标值、再由 Class_PID 减去实测值的顺序。 */
    const float angle_target = -yaw_rad + error;
    error = angle_target - (-yaw_rad);
    if (fabsf(error) < cfg->angle_dead_rad) error = 0.0f;
    else if (fabsf(error) > cfg->angle_dead_rad) error -= copysignf(cfg->angle_dead_rad, error);
#else
    error -= limit(error, cfg->angle_dead_rad);
#endif
    loop->reference_rad_s = limit(cfg->angle_kp * error, max);
    float correction = limit(cfg->gyro_kp * (loop->reference_rad_s + gyro_z_rad_s), max);
    *w_rad_s = limit(loop->reference_rad_s + correction, max);
    return true;
}

#if APP_CHASSIS_DEFAULT
/* 每轮独立计算 M3508 速度环，输出 C620 的电流指令刻度。 */
bool chassis_wheel_current(alg_pid_t *pid, float target, float measured, int32_t *raw)
{
    if (!pid || !raw || !isfinite(target) || !isfinite(measured) || !isfinite(pid->integral) ||
        !isfinite(pid->ki) || pid->ki <= 0.0f) {
        return false;
    }
    /* 生成表中参数为电调刻度。还原为原车的轮端力矩单位，按 1 ms 积分。
     * 先约束上次累积的误差，再加入本拍误差，最后对总力矩限幅。 */
    const float ratio = 3591.0f / 187.0f;
    const float torque_per_amp = 0.3f / ratio;
    const float counts_per_amp = 16384.0f / 20.0f;
    const float per_count = 0.3f / counts_per_amp;
    const float error = target - measured;
    const float bound = pid->integral_limit / pid->ki;
    pid->integral = fminf(bound, fmaxf(-bound, pid->integral)) + 0.001f * error;
    const float torque = (pid->kp * per_count) * error + (pid->ki * per_count) * pid->integral;
    const float max = pid->output_limit * per_count;
    const float limited = fminf(max, fmaxf(-max, torque));
    *raw = (int32_t)(limited / torque_per_amp / ratio * counts_per_amp);
    return true;
}
#endif
