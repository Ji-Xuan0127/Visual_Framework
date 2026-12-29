#include "dvc_dm_group_control.h"

#include <math.h>

#define TAU 6.28318530718f
#define DM_GROUP_TIMEOUT_MS 100u

static void reset_loops(dm_group_control_t *ctrl)
{
    alg_pid_reset(&ctrl->position_pid);
    alg_pid_reset(&ctrl->velocity_pid);
    ctrl->last_mode = DM_GROUP_STOP;
}

static bool valid_scale(const dm_group_control_t *ctrl)
{
    float scale = ctrl->gear_ratio * ctrl->torque_per_amp * ctrl->full_current_a;
    return ctrl->gear_ratio > 0 && ctrl->torque_per_amp > 0 &&
           ctrl->full_current_a > 0 && isfinite(scale) && scale > 0;
}

bool dm_group_online(const dm_group_control_t *ctrl, uint32_t now_ms)
{
    return ctrl && ctrl->has_feedback && (uint32_t)(now_ms - ctrl->last_rx_ms) < DM_GROUP_TIMEOUT_MS;
}

bool dm_group_update(dm_group_control_t *ctrl, const dm_group_feedback_t *fb, uint32_t rx_ms)
{
    if (!ctrl || !fb || fb->encoder >= 8192 || !valid_scale(ctrl)) {
        return false;
    }

    float torque = fb->current_ma * 0.001f * ctrl->torque_per_amp * ctrl->gear_ratio;
    if (!isfinite(torque)) {
        return false;
    }
    if (!dm_group_online(ctrl, rx_ms)) {
        /* 和原驱动一样，首帧从零点取最近一圈，断线期间不猜测圈数。 */
        reset_loops(ctrl);
        ctrl->total_ticks = ctrl->encoder_offset;
        ctrl->previous_encoder = 0;
    }
    /* 必须保证相邻两次采样间转动小于半圈，超过半圈无法唯一确定方向。 */
    int32_t delta = (int32_t)fb->encoder - ctrl->previous_encoder;
    if (delta > 4096) {
        delta -= 8192;
    } else if (delta < -4096) {
        delta += 8192;
    }
    ctrl->total_ticks += delta;
    ctrl->previous_encoder = fb->encoder;
    ctrl->position_rad = (float)ctrl->total_ticks * (TAU / 8192.0f);
    ctrl->velocity_rad_s = fb->speed_raw * (TAU / 6000.0f); /* 0.01 rpm 转 rad/s */
    ctrl->torque_nm = torque;
    ctrl->last_rx_ms = rx_ms;
    ctrl->has_feedback = true;
    return true;
}

bool dm_group_step(dm_group_control_t *ctrl, const dm_group_target_t *target,
                   uint32_t now_ms, float dt_s, int32_t *raw_current)
{
    if (raw_current) {
        *raw_current = 0;
    }
    if (!ctrl) {
        return false;
    }
    if (!dm_group_online(ctrl, now_ms)) {
        ctrl->has_feedback = false;
        goto stop;
    }
    if (!target || !raw_current || !valid_scale(ctrl) || !isfinite(dt_s) || dt_s <= 0 ||
        target->mode < DM_GROUP_CURRENT || target->mode > DM_GROUP_POSITION) {
        goto stop;
    }
    if (target->mode != ctrl->last_mode) {
        reset_loops(ctrl);
    }

    float velocity = target->velocity_rad_s;
    float torque = target->torque_nm;
    if (target->mode == DM_GROUP_POSITION) {
        float position = target->position_rad;
        float period = 2.0f * ctrl->nearest_rad;
        if (!isfinite(period) || period < 0) {
            goto stop;
        }
        if (period > 0) {
            position = ctrl->position_rad + remainderf(position - ctrl->position_rad, period);
        }
        if (!alg_pid_step(&ctrl->position_pid, position, ctrl->position_rad, dt_s, &velocity)) {
            goto stop;
        }
    }
    if (target->mode != DM_GROUP_CURRENT &&
        !alg_pid_step(&ctrl->velocity_pid, velocity + target->ff_velocity_rad_s,
                      ctrl->velocity_rad_s, dt_s, &torque)) {
        goto stop;
    }

    /* 由输出轴力矩还原为电调电流，先限幅再转换为有符号整数刻度。 */
    float full_torque = ctrl->gear_ratio * ctrl->torque_per_amp * ctrl->full_current_a;
    float requested = torque + target->ff_torque_nm;
    if (!isfinite(requested)) {
        goto stop;
    }
    float limited = fminf(full_torque, fmaxf(-full_torque, requested));
    *raw_current = (int32_t)(limited / full_torque * 16384.0f);
    ctrl->last_mode = target->mode;
    return true;

stop:
    reset_loops(ctrl);
    return false;
}
