/* 移植 RC_Chassis_11.2 / 4_Task/tsk_chassis_action.cpp 的遥控及下发逻辑。
 * 复用框架的主循环、反馈路由、速度环和共享帧。此处不启动外设或打开供电。 */
#include "tsk_chassis_action.h"

#if APP_USE_CHASSIS
#include "tsk_background.h"
#include "tsk_motor.h"
#include <math.h>

static chassis_status_t state;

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
    return true;
}

static bool set_velocity(const task_status_t *status, uint32_t now)
{
    const remote_control_t *rc = &status->controller;
    const chassis_config_t *cfg = &chassis_config;
    state.command = (chassis_speed_t){
        .vx_m_s = rc->x * cfg->v_max_m_s,
        .vy_m_s = rc->y * cfg->v_max_m_s,
        .w_rad_s = 0.0f  /* 未配置航向反馈时只平移 */
    };
#if APP_USE_HWT101CT
    float target = status->heading_zero_rad + rc->heading_rad;
    float yaw = status->heading.yaw_rad;
#if APP_USE_CODEX_REVISE
    /* 在 RAM 中扣除首次航向，与原车归零后的坐标系一致。 */
    target = rc->heading_rad;
    yaw -= status->heading_zero_rad;
#endif
    if (cfg->heading && !chassis_heading_step(cfg, &state.heading,
            target, yaw,
            status->heading.gyro_z_rad_s, &state.command.w_rad_s)) {
        return false;
    }
#endif
    if (!chassis_solve_motion(cfg, &state.command, state.wheel_rad_s)) {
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
    /* 原车仅要求有效的 SWA 关闭→开启，自定义模式还需检查摇杆中位。 */
#if APP_USE_CODEX_REVISE
    const bool allow_start = true;
#else
    const bool allow_start = chassis_config.heading ? rc->neutral : (rc->x == 0.0f && rc->y == 0.0f);
#endif
    if (!state.armed) {
        bool allow = state.ready && allow_start;
        state.ready = false;
        if (!allow || !arm_wheels(now)) {
            return;
        }
    }
    if (!state.running) {
        /* 传统达妙的使能是异步的。所有电调确认前不刷新目标，沿用 20 ms 超时。 */
        if (!allow_start) {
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
