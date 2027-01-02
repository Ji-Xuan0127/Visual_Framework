#include "tsk_motor.h"

#if APP_MOTOR_COUNT
#if APP_CHASSIS_DEFAULT
#include "chassis.h"
#endif
#include <math.h>
#include <stddef.h>

_Static_assert(AXIS_COUNT == APP_MOTOR_COUNT, "电机配置与任务层不一致");
enum { RX_TIMEOUT_MS = 50, TARGET_TIMEOUT_MS = 20, STOP_REPEATS = 3 };

typedef struct {
    motor_feedback_t fb;
    bool seen, armed, has_target;
    uint32_t rx_ms, target_ms, control_ms;
    uint8_t stops_left;
    float target;
    int32_t last_raw;
} axis_state_t;

static axis_state_t state[AXIS_COUNT];

#if APP_CHASSIS_DEFAULT
static bool is_default_chassis_wheel(motor_axis_t axis)
{
    /* 同一总线的 GM6020 也可能属于第 1 组，必须按实际发送帧区分。 */
    return (unsigned)axis < AXIS_COUNT && motor_configs[axis].kind == MOTOR_DJI &&
           motor_configs[axis].bus == CAN_BUS_1 && motor_configs[axis].tx_id == 0x200u;
}
#endif

const motor_feedback_t *motor_feedback_at(motor_axis_t axis)
{
    return (unsigned)axis < AXIS_COUNT ? &state[axis].fb : NULL;
}

const motor_feedback_t *motor_feedback(void)
{
    /* 兼容原三轴接口。多台同类电机请使用 motor_feedback_at 分别读取。 */
    static motor_feedback_t snapshot;
    for (unsigned i = AXIS_COUNT; i-- > 0;) {
        const motor_feedback_t *fb = &state[i].fb;
        switch (motor_configs[i].kind) {
        case MOTOR_DJI: snapshot.dji = fb->dji; break;
        case MOTOR_DM: snapshot.dm = fb->dm; break;
        case MOTOR_DM_GROUP: snapshot.dm_group = fb->dm_group; break;
        case MOTOR_HT: snapshot.ht = fb->ht; snapshot.ht_fault = fb->ht_fault; break;
        }
    }
    return &snapshot;
}

bool motor_online(motor_axis_t axis, uint32_t now_ms)
{
    return (unsigned)axis < AXIS_COUNT && state[axis].seen &&
           now_ms - state[axis].rx_ms < RX_TIMEOUT_MS;
}

bool motor_read_motion(motor_axis_t axis, uint32_t now_ms, motor_motion_t *out)
{
    if (!out) {
        return false;
    }
    *out = (motor_motion_t){0};
    if (!motor_online(axis, now_ms)) {
        return false;
    }
    const motor_feedback_t *fb = &state[axis].fb;
    switch (motor_configs[axis].kind) {
    case MOTOR_DJI:
        *out = (motor_motion_t){fb->dji.position_rad, fb->dji.velocity_rad_s};
        break;
    case MOTOR_DM:
        *out = (motor_motion_t){fb->dm.position_rad, fb->dm.velocity_rad_s};
        break;
    case MOTOR_DM_GROUP:
        *out = (motor_motion_t){fb->dm_group.position_rad, fb->dm_group.velocity_rad_s};
        break;
    case MOTOR_HT:
        *out = (motor_motion_t){fb->ht.position_rad, fb->ht.velocity_rad_s};
        break;
    default:
        return false;
    }
    return true;
}

bool motor_armed(motor_axis_t axis)
{
    return (unsigned)axis < AXIS_COUNT && state[axis].armed;
}

void motor_stop(motor_axis_t axis)
{
    if ((unsigned)axis >= AXIS_COUNT) {
        return;
    }
    axis_state_t *s = &state[axis];
    s->armed = false;
    s->has_target = false;
    s->target = 0.0f;
    s->last_raw = 0;
    s->stops_left = STOP_REPEATS;
#if APP_CHASSIS_DEFAULT
    /* 原车组在失能时每拍发零，无需重复计数阻挡下一次 SWA 使能。 */
    if (is_default_chassis_wheel(axis)) {
        s->stops_left = 0;
    }
#endif
#if APP_DJI_PID
    if (motor_configs[axis].speed_pid) {
        alg_pid_reset(motor_configs[axis].speed_pid);
    }
#endif
#if APP_USE_DM_GROUP
    if (motor_configs[axis].group_ctrl) {
        /* 使下一次 dm_group_step 切换模式时重置两级 PID。 */
        motor_configs[axis].group_ctrl->last_mode = DM_GROUP_STOP;
    }
#endif
}

static bool decode(const motor_config_t *cfg, const can_rx_t *rx, motor_feedback_t *fb)
{
    switch (cfg->kind) {
#if APP_USE_DJI
    case MOTOR_DJI:
        return dji_decode(&cfg->dji, &rx->frame, &fb->dji);
#endif
#if APP_USE_DM
    case MOTOR_DM:
        return dm_decode(&cfg->dm, &rx->frame, &fb->dm);
#endif
#if APP_USE_DM_GROUP
    case MOTOR_DM_GROUP:
        if (!dm_group_decode(cfg->group_id, &rx->frame, &fb->dm_group)) {
            return false;
        }
        /* 阻塞后可能先收到新帧、再调度 motor_tick。跨越任务层的离线阈值时，
         * 让原控制器重新建立编码器起点，避免把断线期间的运动累加到旧圈数。 */
        if (rx->received_ms - cfg->group_ctrl->last_rx_ms >= RX_TIMEOUT_MS) {
            cfg->group_ctrl->has_feedback = false;
        }
        if (!dm_group_update(cfg->group_ctrl, &fb->dm_group, rx->received_ms)) {
            return false;
        }
        fb->dm_group.position_rad = cfg->group_ctrl->position_rad;
        return true;
#endif
#if APP_USE_HT
    case MOTOR_HT:
        if (!ht_decode(&cfg->ht, &rx->frame, &fb->ht)) {
            return false;
        }
        if (fb->ht.has_fault_code) {
            fb->ht_fault = fb->ht.fault != 0;
        }
        return true;
#endif
    default:
        return false;
    }
}

void motor_on_rx(can_bus_t bus, const can_rx_t *rx)
{
    if (!rx) {
        return;
    }
    for (unsigned i = 0; i < AXIS_COUNT; ++i) {
        const motor_config_t *cfg = &motor_configs[i];
        axis_state_t *s = &state[i];
        if (bus != cfg->bus || rx->frame.id != cfg->rx_id) {
            continue;
        }
        bool gap = s->seen && !motor_online(i, rx->received_ms);
        if (!decode(cfg, rx, &s->fb)) {
            continue; /* ID 相同也要检查帧格式、长度和协议载荷 */
        }
        if (gap && cfg->kind == MOTOR_DJI) {
            s->fb.dji.travel_ticks = 0;
            s->fb.dji.position_rad = 0.0f;
        }
        if (s->armed && (gap || (cfg->kind == MOTOR_DM && s->fb.dm.status != DM_STATUS_ENABLED)
                         || s->fb.ht_fault)) {
            motor_stop(i);
        }
        s->rx_ms = rx->received_ms;
        s->seen = true;
        return;
    }
}

bool motor_probe(motor_axis_t axis)
{
    if ((unsigned)axis >= AXIS_COUNT) {
        return false;
    }
#if APP_USE_DM || APP_USE_HT
    const motor_config_t *cfg = &motor_configs[axis];
    can_frame_t frame;
#if APP_USE_DM
    if (cfg->kind == MOTOR_DM && dm_build_query(&cfg->dm, &frame)) {
        return can_send(cfg->bus, &frame);
    }
#endif
#if APP_USE_HT
    if (cfg->kind == MOTOR_HT && ht_query(&cfg->ht, &frame)) {
        return can_send(cfg->bus, &frame);
    }
#endif
#endif
    return false;
}

bool motor_arm(motor_axis_t axis, uint32_t now_ms)
{
    if (!motor_online(axis, now_ms) || state[axis].armed || state[axis].stops_left ||
        state[axis].fb.ht_fault) {
        return false;
    }
    axis_state_t *s = &state[axis];
#if APP_USE_DM
    const motor_config_t *cfg = &motor_configs[axis];
    if (cfg->kind == MOTOR_DM) {
        can_frame_t frame;
        if (s->fb.dm.status != DM_STATUS_DISABLED ||
            !dm_build_command(&cfg->dm, DM_CMD_ENABLE, &frame) || !can_send(cfg->bus, &frame)) {
            return false;
        }
    }
#endif
    s->armed = true;
    s->has_target = false;
    s->target_ms = s->control_ms = now_ms;
    return true;
}

bool motor_set_target(motor_axis_t axis, float value, uint32_t now_ms)
{
    if (!motor_armed(axis)) {
        return false;
    }
    const motor_config_t *cfg = &motor_configs[axis];
    axis_state_t *s = &state[axis];
    if (!isfinite(value) || fabsf(value) > cfg->limit || !motor_online(axis, now_ms) ||
        now_ms - s->target_ms >= TARGET_TIMEOUT_MS) {
        motor_stop(axis);
        return false;
    }
    if (cfg->kind == MOTOR_DM && s->fb.dm.status != DM_STATUS_ENABLED) {
        return false; /* 等待使能确认，不能用连续写目标掩盖使能超时 */
    }
    s->target = value;
    s->target_ms = now_ms;
    s->has_target = true;
    return true;
}

#if APP_USE_DM || APP_USE_HT
/* 传统达妙与高擎按单机发帧。按当前模式解释目标的单位，不在这里切换固件模式。 */
static bool send_single(motor_axis_t axis, bool stop)
{
    const motor_config_t *cfg = &motor_configs[axis];
    float value = state[axis].target;
    can_frame_t frame;
#if APP_USE_DM
    if (cfg->kind == MOTOR_DM) {
        if (stop) {
            return dm_build_command(&cfg->dm, DM_CMD_DISABLE, &frame) && can_send(cfg->bus, &frame);
        }
        bool ok;
        switch (cfg->dm.mode) {
        case DM_MODE_MIT:
            ok = dm_build_mit(&cfg->dm, 0, 0, 0, 0, value, &frame);
            break;
        case DM_MODE_POS_VEL:
            ok = dm_build_pos_vel(&cfg->dm, value, cfg->speed_limit, &frame);
            break;
        case DM_MODE_VELOCITY:
            ok = dm_build_velocity(&cfg->dm, value, &frame);
            break;
        case DM_MODE_EMIT:
            ok = dm_build_emit(&cfg->dm, value, cfg->speed_limit, cfg->current_limit, &frame);
            break;
        default:
            return false;
        }
        return ok && can_send(cfg->bus, &frame);
    }
#endif
#if APP_USE_HT
    if (cfg->kind == MOTOR_HT) {
        if (stop) {
            return ht_stop(&cfg->ht, &frame) && can_send(cfg->bus, &frame);
        }
        ht_command_t cmd = {
            .mode = cfg->ht_mode, .position_rad = value,
            .velocity_rad_s = cfg->ht_mode == HT_VELOCITY ? value : cfg->speed_limit,
            .torque_nm = cfg->ht_mode == HT_TORQUE ? value : cfg->torque_limit
        };
        return ht_encode(&cfg->ht, &cmd, &frame) && can_send(cfg->bus, &frame) &&
               (cfg->ht.protocol == HT_S2 || motor_probe(axis));
    }
#endif
    return false;
}
#endif

#if APP_GROUP_COUNT
static bool calculate_slot(motor_axis_t axis, uint32_t now_ms, int32_t *raw)
{
    const motor_config_t *cfg = &motor_configs[axis];
    axis_state_t *s = &state[axis];
    uint32_t elapsed = now_ms - s->control_ms;
    s->control_ms = now_ms;
    if (cfg->kind == MOTOR_DJI) {
        float output = s->target;
#if APP_DJI_PID
        if (cfg->speed_pid && !alg_pid_step(cfg->speed_pid, s->target, s->fb.dji.velocity_rad_s,
                                             elapsed * 0.001f, &output)) {
            return false;
        }
#endif
        *raw = (int32_t)output;
        return true;
    }
#if APP_USE_DM_GROUP
    dm_group_target_t target = { .mode = cfg->group_mode };
    switch (target.mode) {
    case DM_GROUP_CURRENT:  target.torque_nm = s->target; break;
    case DM_GROUP_VELOCITY: target.velocity_rad_s = s->target; break;
    case DM_GROUP_POSITION: target.position_rad = s->target; break;
    default: return false;
    }
    return dm_group_step(cfg->group_ctrl, &target, now_ms, elapsed * 0.001f, raw);
#else
    (void)elapsed;
    return false;
#endif
}

static bool send_group(const motor_group_t *group, const int32_t raw[4])
{
    can_frame_t frame;
#if APP_USE_DJI
    if (group->kind == MOTOR_DJI) {
        dji_command_t commands[4];
        size_t n = 0;
        for (unsigned slot = 0; slot < 4; ++slot) {
            motor_axis_t axis = group->axes[slot];
            if (axis != AXIS_COUNT) {
                commands[n++] = (dji_command_t){motor_configs[axis].dji, raw[slot]};
            }
        }
        return dji_group_build(commands, n, &frame) && can_send(group->bus, &frame);
    }
#endif
#if APP_USE_DM_GROUP
    if (group->kind == MOTOR_DM_GROUP) {
        return dm_group_build(group->number, raw, &frame) && can_send(group->bus, &frame);
    }
#endif
    return false;
}

/* 共享帧每毫秒合并一次。单台停机只清自己的槽，不能把其他运行中的电机清零。 */
static void tick_group(const motor_group_t *group, uint32_t now_ms)
{
    int32_t raw[4] = {0};
    bool pending = false;
#if APP_CHASSIS_DEFAULT
    const bool wheels = is_default_chassis_wheel(group->axes[0]);
    pending = wheels;
#endif
    for (unsigned slot = 0; slot < 4; ++slot) {
        motor_axis_t axis = group->axes[slot];
        if (axis == AXIS_COUNT) {
            continue;
        }
        axis_state_t *s = &state[axis];
#if APP_CHASSIS_DEFAULT
        if (wheels) {
            /* 整帧在同一个控制周期内产生，任一轮异常时四轮一起清零。 */
            if (!s->armed || !s->has_target ||
                !chassis_wheel_current(motor_configs[axis].speed_pid, s->target,
                                        s->fb.dji.velocity_rad_s, &raw[slot])) {
                for (unsigned j = 0; j < 4; ++j) {
                    motor_axis_t other = group->axes[j];
                    if (motor_armed(other)) motor_stop(other);
                    raw[j] = 0;
                }
                break;
            }
            s->control_ms = now_ms;
            s->last_raw = raw[slot];
            continue;
        }
#endif
        if (s->armed && s->has_target) {
            if (now_ms != s->control_ms) {
                if (!calculate_slot(axis, now_ms, &s->last_raw)) {
                    motor_stop(axis);
                }
                pending = true;
            }
            raw[slot] = s->last_raw;
        }
        pending |= s->stops_left != 0;
    }
    if (!pending) {
        return;
    }
    bool sent = send_group(group, raw);
    for (unsigned slot = 0; slot < 4; ++slot) {
        motor_axis_t axis = group->axes[slot];
        if (axis == AXIS_COUNT) {
            continue;
        }
        if (!sent && state[axis].armed) {
            motor_stop(axis);
        } else if (sent && state[axis].stops_left) {
            --state[axis].stops_left;
        }
    }
}
#endif

void motor_tick(uint32_t now_ms)
{
    for (unsigned i = 0; i < AXIS_COUNT; ++i) {
        axis_state_t *s = &state[i];
        if (s->seen && !motor_online(i, now_ms)) {
            s->seen = false;
            s->fb.dji.initialized = false;
#if APP_USE_DM_GROUP
            if (motor_configs[i].group_ctrl) {
                motor_configs[i].group_ctrl->has_feedback = false;
            }
#endif
        }
        uint32_t elapsed = now_ms - s->control_ms;
        if (s->armed && (!s->seen || now_ms - s->target_ms >= TARGET_TIMEOUT_MS ||
                         elapsed >= TARGET_TIMEOUT_MS)) {
            motor_stop(i);
        }
#if APP_USE_DM || APP_USE_HT
        const motor_config_t *cfg = &motor_configs[i];
        if (cfg->kind == MOTOR_DM || cfg->kind == MOTOR_HT) {
            if (s->armed && s->has_target && elapsed >= cfg->period_ms) {
                s->control_ms = now_ms;
                if (!send_single(i, false)) {
                    motor_stop(i);
                }
            }
            /* 发送失败时保留停机请求，通信恢复也不会重新解锁。 */
            if (s->stops_left && send_single(i, true)) {
                --s->stops_left;
            }
        }
#endif
    }
#if APP_GROUP_COUNT
    for (unsigned i = 0; i < APP_GROUP_COUNT; ++i) {
        tick_group(&motor_groups[i], now_ms);
    }
#endif
}
#endif
