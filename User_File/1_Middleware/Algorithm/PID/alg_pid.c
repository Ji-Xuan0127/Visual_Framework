#include "alg_pid.h"

#include <math.h>

static float clamp(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    return value < -limit ? -limit : value;
}

void alg_pid_reset(alg_pid_t *pid)
{
    if (pid) {
        pid->integral = 0.0f;
        pid->previous_measurement = 0.0f;
        pid->has_measurement = false;
    }
}

bool alg_pid_step(alg_pid_t *pid, float target, float measured, float dt_s, float *out)
{
    if (!pid || !out || !isfinite(target) || !isfinite(measured) ||
        !isfinite(dt_s) || dt_s <= 0.0f ||
        !isfinite(pid->kp) || !isfinite(pid->ki) || !isfinite(pid->kd) ||
        !isfinite(pid->integral) || !isfinite(pid->previous_measurement) ||
        !isfinite(pid->integral_limit) || pid->integral_limit < 0.0f ||
        !isfinite(pid->output_limit) || pid->output_limit <= 0.0f) {
        goto invalid;
    }

    /* 对测量值求微分，目标突变时不会产生微分尖峰。复位后的第一拍没有微分项。 */
    float error = target - measured;
    float pd = pid->kp * error;
    if (pid->has_measurement && pid->kd != 0.0f) {
        pd -= pid->kd * (measured - pid->previous_measurement) / dt_s;
    }

    float limit = pid->output_limit;
    float integral = 0.0f;
    if (pid->ki != 0.0f && pid->integral_limit > 0.0f) {
        float previous = clamp(pid->integral, pid->integral_limit);
        float next = previous + pid->ki * error * dt_s;
        if (!isfinite(next)) {
            goto invalid;
        }
        integral = clamp(next, pid->integral_limit);
        /* 只阻止继续加深饱和的积分增量，允许反向误差立即释放已积累的积分。 */
        if (integral > previous && pd + integral > limit) {
            integral = fmaxf(previous, limit - pd);
        } else if (integral < previous && pd + integral < -limit) {
            integral = fminf(previous, -limit - pd);
        }
    }

    float output = pd + integral;
    if (!isfinite(output)) {
        goto invalid;
    }
    pid->integral = integral;
    pid->previous_measurement = measured;
    pid->has_measurement = true;
    *out = clamp(output, limit);
    return true;

invalid:
    alg_pid_reset(pid);
    if (out) {
        *out = 0.0f;
    }
    return false;
}

/* dm02_test_pure / alg_pid.cpp */
void alg_pure_pid_reset(alg_pure_pid_t *p)
{
    if (!p) return;
    p->integral = p->previous_measurement = p->previous_error = p->previous_target = 0.0f;
}

bool alg_pure_pid_step(alg_pure_pid_t *p, float target, float measured, float dt_s, float *out)
{
    if (!p || !out || !isfinite(target) || !isfinite(measured) || !isfinite(dt_s) || dt_s <= 0 ||
        !isfinite(p->kp) || !isfinite(p->ki) || !isfinite(p->kd) || !isfinite(p->kf) ||
        !isfinite(p->integral_limit) || p->integral_limit < 0 ||
        !isfinite(p->output_limit) || p->output_limit < 0 ||
        !isfinite(p->dead_zone) || p->dead_zone < 0 ||
        !isfinite(p->separate) || p->separate < 0 ||
        !isfinite(p->variable_a) || p->variable_a < 0 ||
        !isfinite(p->variable_b) || p->variable_b < p->variable_a) goto invalid;

    float error = target - measured;
    float magnitude = fabsf(error);
    if (magnitude <= p->dead_zone) {
        target = measured;
        error = magnitude = 0;
    } else {
        error -= copysignf(p->dead_zone, error);
    }

    float ratio = 1.0f;
    if (p->variable_b > 0.0f && magnitude > p->variable_a) {
        ratio = magnitude >= p->variable_b ? 0.0f :
                (p->variable_b - magnitude) / (p->variable_b - p->variable_a);
    }
    if (p->ki == 0 || (p->separate > 0 && magnitude >= p->separate)) {
        p->integral = 0.0f;
    } else {
        p->integral += ratio * dt_s * error;
        if (!isfinite(p->integral)) goto invalid;
        if (p->integral_limit > 0) p->integral = clamp(p->integral, p->integral_limit / fabsf(p->ki));
    }
    float delta = p->derivative_on_measurement ? p->previous_measurement - measured :
                                                error - p->previous_error;
    float output = p->kp * error + p->ki * p->integral + p->kd * delta / dt_s +
                   p->kf * (target - p->previous_target);
    if (!isfinite(output)) goto invalid;
    p->previous_measurement = measured;
    p->previous_target = target;
    p->previous_error = error;
    *out = p->output_limit > 0 ? clamp(output, p->output_limit) : output;
    return true;

invalid:
    alg_pure_pid_reset(p);
    if (out) *out = 0.0f;
    return false;
}
