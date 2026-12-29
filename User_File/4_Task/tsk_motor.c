#include "tsk_motor.h"
#include "alg_pid.h"
#include <math.h>

/* ===== 按实际接线和电机上位机参数修改这里 =====
 * GM6020 的 1~4 号与 C610/C620 的 5~8 号反馈 ID 重合。
 * 本例将三种协议分开接线。大疆示例独占 0x200，其他三个槽位会发零！ */
static const can_bus_t buses[AXIS_COUNT] = {
    [AXIS_DJI] = CAN_BUS_3, [AXIS_DM] = CAN_BUS_2, [AXIS_HT] = CAN_BUS_1
};
/* 高擎沿用 HT_Motor_Try 中的 CAN1、站号 1、S2 和 10 ms 发送周期。 */
static const uint32_t periods_ms[AXIS_COUNT] = {
    [AXIS_DJI] = 1, [AXIS_DM] = 1, [AXIS_HT] = 10
};
static const dji_config_t dji = { .model = DJI_M3508, .id = 1 };
static const dm_config_t dm = DM_J4310_CONFIG(1, 0, DM_MODE_MIT);
static const ht_config_t ht = { .model = HT_4530, .protocol = HT_S2, .id = 1 };

/* 示例限值用于低输出联调，不代表实际机构的安全限位。PID 参数须按负载整定。 */
static const float target_limit[AXIS_COUNT] = {
    [AXIS_DJI] = 500.0f, [AXIS_DM] = 0.3f, [AXIS_HT] = 0.5f
};
static alg_pid_t speed_pid = {
    .kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .integral_limit = 200.0f, .output_limit = 800.0f
};
enum { RX_TIMEOUT_MS = 50, TARGET_TIMEOUT_MS = 20, STOP_REPEATS = 3 };

typedef struct {
    bool seen, armed, has_target;
    uint32_t rx_ms, target_ms, control_ms;
    uint8_t stops_left;
    float target;
} axis_state_t;

static axis_state_t state[AXIS_COUNT];
static motor_feedback_t feedback;

const motor_feedback_t *motor_feedback(void)
{
    return &feedback;
}

bool motor_online(motor_axis_t axis, uint32_t now_ms)
{
    return (unsigned)axis < AXIS_COUNT && state[axis].seen &&
           now_ms - state[axis].rx_ms < RX_TIMEOUT_MS;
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
    s->stops_left = STOP_REPEATS;
    if (axis == AXIS_DJI) {
        alg_pid_reset(&speed_pid);
    }
}

void motor_on_rx(can_bus_t bus, const can_rx_t *rx)
{
    if (!rx) {
        return;
    }
    motor_axis_t axis;
    if (bus == buses[AXIS_DJI] && dji_decode(&dji, &rx->frame, &feedback.dji)) {
        axis = AXIS_DJI;
    } else if (bus == buses[AXIS_DM] && dm_decode(&dm, &rx->frame, &feedback.dm)) {
        axis = AXIS_DM;
    } else if (bus == buses[AXIS_HT] && ht_decode(&ht, &rx->frame, &feedback.ht)) {
        axis = AXIS_HT;
        if (feedback.ht.has_fault_code) {
            feedback.ht_fault = feedback.ht.fault != 0;
        }
    } else {
        return; /* 无关 ID、错误 DLC、错误帧类型都不能刷新在线状态 */
    }

    axis_state_t *s = &state[axis];
    bool gap = s->seen && !motor_online(axis, rx->received_ms);
    if (gap && axis == AXIS_DJI) {
        feedback.dji.travel_ticks = 0; /* 断线期间可能转过多圈，重新建立起点 */
    }
    if (s->armed && (gap || (axis == AXIS_DM && feedback.dm.status != DM_STATUS_ENABLED) ||
                     (axis == AXIS_HT && feedback.ht_fault))) {
        motor_stop(axis);
    }
    s->rx_ms = rx->received_ms;
    s->seen = true;
}

bool motor_probe(motor_axis_t axis)
{
    can_frame_t frame;
    if (axis == AXIS_DM && dm_build_query(&dm, &frame)) {
        return can_send(buses[axis], &frame);
    }
    if (axis == AXIS_HT && ht_query(&ht, &frame)) {
        return can_send(buses[axis], &frame);
    }
    return false;
}

bool motor_arm(motor_axis_t axis, uint32_t now_ms)
{
    if (!motor_online(axis, now_ms) || state[axis].armed || state[axis].stops_left ||
        (axis == AXIS_HT && feedback.ht_fault)) {
        return false;
    }
    if (axis == AXIS_DM) {
        can_frame_t frame;
        if (feedback.dm.status != DM_STATUS_DISABLED ||
            !dm_build_command(&dm, DM_CMD_ENABLE, &frame) || !can_send(buses[axis], &frame)) {
            return false;
        }
    }
    axis_state_t *s = &state[axis];
    s->armed = true;
    s->has_target = false;
    s->target_ms = now_ms;
    s->control_ms = now_ms;
    return true;
}

bool motor_set_target(motor_axis_t axis, float value, uint32_t now_ms)
{
    if (!motor_armed(axis)) {
        return false;
    }
    axis_state_t *s = &state[axis];
    if (!isfinite(value) || fabsf(value) > target_limit[axis] || !motor_online(axis, now_ms) ||
        now_ms - s->target_ms >= TARGET_TIMEOUT_MS) {
        motor_stop(axis);
        return false;
    }
    if (axis == AXIS_DM && feedback.dm.status != DM_STATUS_ENABLED) {
        return false; /* 等待使能确认，不能用连续写目标掩盖使能超时 */
    }
    s->target = value;
    s->target_ms = now_ms;
    s->has_target = true;
    return true;
}

static bool send_dji(int32_t value)
{
    can_frame_t frame;
    dji_command_t cmd = { .motor = dji, .value = value };
    return dji_group_build(&cmd, 1, &frame) && can_send(buses[AXIS_DJI], &frame);
}

static bool send_stop(motor_axis_t axis)
{
    can_frame_t frame;
    switch (axis) {
    case AXIS_DJI:
        return send_dji(0);
    case AXIS_DM:
        return dm_build_command(&dm, DM_CMD_DISABLE, &frame) && can_send(buses[axis], &frame);
    case AXIS_HT:
        return ht_stop(&ht, &frame) && can_send(buses[axis], &frame);
    default:
        return false;
    }
}

static bool send_target(motor_axis_t axis, float target, uint32_t elapsed_ms)
{
    can_frame_t frame;
    switch (axis) {
    case AXIS_DJI: {
        float output;
        return alg_pid_step(&speed_pid, target, feedback.dji.speed_rpm,
                            (float)elapsed_ms * 0.001f, &output) && send_dji((int32_t)output);
    }
    case AXIS_DM:
        /* 纯力矩模式，位置、速度、刚度、阻尼均给 0。 */
        return dm_build_mit(&dm, 0, 0, 0, 0, target, &frame) && can_send(buses[axis], &frame);
    case AXIS_HT: {
        ht_command_t cmd = {.mode = HT_VELOCITY, .velocity_rad_s = target};
        return ht_encode(&ht, &cmd, &frame) && can_send(buses[axis], &frame) &&
               (ht.protocol == HT_S2 || motor_probe(axis));
    }
    default:
        return false;
    }
}

void motor_tick(uint32_t now_ms)
{
    for (motor_axis_t axis = AXIS_DJI; axis < AXIS_COUNT; ++axis) {
        axis_state_t *s = &state[axis];
        if (s->seen && !motor_online(axis, now_ms)) {
            s->seen = false;
            if (axis == AXIS_DJI) {
                feedback.dji.initialized = false;
            }
        }
        uint32_t elapsed = now_ms - s->control_ms;
        if (s->armed && (!s->seen || now_ms - s->target_ms >= TARGET_TIMEOUT_MS ||
                         elapsed >= TARGET_TIMEOUT_MS)) {
            motor_stop(axis);
        }
        if (s->armed && s->has_target && elapsed >= periods_ms[axis]) {
            s->control_ms = now_ms;
            if (!send_target(axis, s->target, elapsed)) {
                motor_stop(axis);
            }
        }
        /* 发送失败时保留停机请求。通信恢复也不会重新解锁。 */
        if (s->stops_left && send_stop(axis)) {
            --s->stops_left;
        }
    }
}
