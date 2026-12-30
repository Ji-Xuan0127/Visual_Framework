/* 移植 RC_Chassis_11.2 / 4_Task/tsk_chassis_action.cpp 的遥控及下发逻辑。
 * 复用框架的主循环、反馈路由、速度环和共享帧。此处不启动外设或打开供电。 */
#include "tsk_chassis_action.h"

#if APP_USE_CHASSIS
#include "tsk_background.h"
#include "tsk_motor.h"
#include <math.h>

static chassis_status_t state;
static uint32_t last_ms;

const chassis_status_t *chassis_status(void)
{
    return &state;
}

void chassis_stop(void)
{
    if (state.armed) {
        for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
            motor_axis_t axis = chassis_config.wheels[i].axis;
            if (motor_armed(axis)) {
                motor_stop(axis);
            }
        }
    }
    state = (chassis_status_t){0};
}

void chassis_check_motors(void)
{
    if (state.armed) {
        for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
            if (!motor_armed(chassis_config.wheels[i].axis)) {
                chassis_stop();
                return;
            }
        }
    }
}

static bool wheels_online(uint32_t now)
{
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        motor_axis_t axis = chassis_config.wheels[i].axis;
        can_stats_t stats;
        if (!motor_online(axis, now) || !can_get_stats(motor_configs[axis].bus, &stats) ||
            stats.bus_off || motor_armed(axis) != state.armed) {
            return false;
        }
    }
    return true;
}

/* 调用前已检查全部轮轴。如果中途某个电调拒绝使能，撤销本次已解锁的轴。 */
static bool arm_wheels(uint32_t now)
{
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        if (!motor_arm(chassis_config.wheels[i].axis, now)) {
            for (unsigned j = 0; j < i; ++j) {
                motor_stop(chassis_config.wheels[j].axis);
            }
            return false;
        }
    }
    state.armed = true;
    last_ms = now;
    return true;
}

static bool set_velocity(const task_status_t *status, uint32_t now)
{
    const remote_control_t *rc = &status->controller;
    const chassis_config_t *cfg = &chassis_config;
    state.command = (chassis_speed_t){
        .vx_m_s = rc->x * cfg->v_max_m_s,
        .vy_m_s = rc->y * cfg->v_max_m_s,
        .w_rad_s = rc->turn * cfg->w_max_rad_s
    };
#if APP_USE_HWT101CT
    if (cfg->heading && !chassis_heading_step(cfg, &state.heading, rc->fixed_heading,
            status->heading_zero_rad + rc->heading_rad, state.command.w_rad_s,
            status->heading.yaw_rad, status->heading.gyro_z_rad_s,
            (now - last_ms) * 0.001f, &state.command.w_rad_s)) {
        return false;
    }
#endif
    last_ms = now;
    if (!chassis_solve(cfg, state.command, state.wheel_rad_s)) {
        return false;
    }
    /* 单轮的目标限幅可能更低。四轮一起降速，保持平移、旋转的比例。 */
    float scale = 1.0f;
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        float magnitude = fabsf(state.wheel_rad_s[i]);
        float max = motor_configs[cfg->wheels[i].axis].limit;
        if (magnitude > max) {
            scale = fminf(scale, max / magnitude);
        }
    }
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        motor_axis_t axis = cfg->wheels[i].axis;
        float max = motor_configs[axis].limit;
        float velocity = state.wheel_rad_s[i] * scale * cfg->wheels[i].direction;
        state.wheel_rad_s[i] = fminf(max, fmaxf(-max, velocity));
        if (!motor_set_target(axis, state.wheel_rad_s[i], now)) {
            return false;
        }
    }
    return true;
}

void chassis_tick(uint32_t now)
{
    const task_status_t *status = Task_Status();
    const remote_control_t *rc = &status->controller;
    if (!status->remote_online || !status->can_ready || !status->serial_ready ||
        (chassis_config.heading && !status->heading_online)) {
        chassis_stop();
        return;
    }
    if (!rc->enabled) {
        chassis_stop();
        state.ready = rc->released;
        return;
    }
    if (!wheels_online(now)) {
        chassis_stop();
        return;
    }
    /* 上电、掉线或故障后不接受一直保持的高档。必须先关闭，再回中切到使能档。 */
    if (!state.armed) {
        bool allow = state.ready && rc->neutral && !(chassis_config.heading && rc->fixed_heading);
        state.ready = false;
        if (!allow || !arm_wheels(now)) {
            return;
        }
    }
    if (!state.running) {
        /* 传统达妙的使能是异步的。所有电调确认前不刷新目标，沿用 20 ms 超时。 */
        if (!rc->neutral || (chassis_config.heading && rc->fixed_heading)) {
            chassis_stop();
            return;
        }
        for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
            motor_axis_t axis = chassis_config.wheels[i].axis;
            if (motor_configs[axis].kind == MOTOR_DM &&
                motor_feedback_at(axis)->dm.status != DM_STATUS_ENABLED) {
                return;
            }
        }
        state.running = true;
    }
    if (!set_velocity(status, now)) {
        chassis_stop();
    }
}
#endif
