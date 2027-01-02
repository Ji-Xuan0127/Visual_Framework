/* 对照 RC_Chassis_11.2 的 Vofa_Send_Data()，只读控制状态，不向执行器写指令。 */
#include "tsk_usb_vofa.h"

#if APP_USE_USB_VOFA
#include "drv_serial.h"
#include "drv_usb.h"
#include "dvc_vofa.h"
#include "tsk_background.h"
#if APP_USE_CHASSIS
#include "tsk_chassis_action.h"
#include "tsk_motor.h"
#endif
#include <math.h>

_Static_assert(APP_VOFA_COUNT > 0 && APP_VOFA_COUNT <= PLOTTER_CHANNELS, "VOFA 通道数错误");
_Static_assert((APP_VOFA_COUNT + 1) * sizeof(float) <= SERIAL_TX_MAX, "USB 发送帧过长");

#if APP_USE_CHASSIS && APP_USE_HWT101CT
/* 默认控制器的目标角已经扣除启动零位。自定义控制器保存的是传感器绝对角。 */
static float relative_degrees(float angle)
{
    const float pi = 3.14159265359f;
    float wrapped = remainderf(angle, 2.0f * pi);
    if (wrapped >= pi) wrapped -= 2.0f * pi;
    return wrapped / (pi / 180.0f);
}
#endif

#if APP_USE_CHASSIS
/* 只读本拍状态，便于区分遥控掉线、传感器离线和等待拨动 SWA。
 * 不参与解锁判断，多个条件同时不满足时显示第一个。 */
static unsigned drive_state(const task_status_t *status, const chassis_status_t *drive,
                            uint32_t now_ms)
{
    if (!status->serial_ready) return 1;
    if (!status->remote_online) return 2;
    if (chassis_config.heading && !status->heading_online) return 3;
    if (!status->can_ready) return 4;
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        motor_axis_t axis = chassis_config.wheels[i].axis;
        can_stats_t stats;
        if (!can_get_stats(motor_configs[axis].bus, &stats) || stats.bus_off) return 4;
        if (!motor_online(axis, now_ms)) return 5 + i;
    }
    if (!status->controller.enabled) return 9;
    if (!drive->armed) return 10;
    return drive->running ? 0 : 11;
}
#endif

static float sample(vofa_signal_t signal, uint32_t now_ms)
{
    const task_status_t *status = Task_Status();
    const remote_control_t *rc = &status->controller;
#if APP_USE_CHASSIS
    const chassis_status_t *drive = chassis_status();
    const chassis_speed_t *v = &drive->command;
#else
    (void)now_ms;
#endif
    switch (signal) {
    /* 保留接收机的 11 位刻度，不使用死区处理后的归一化值。 */
    case VOFA_SIG_RIGHT_X: return rc->right_x;
    case VOFA_SIG_LEFT_Y:  return rc->left_y;
    case VOFA_SIG_RIGHT_Y: return rc->right_y;
    case VOFA_SIG_LEFT_X:  return rc->left_x;
    case VOFA_SIG_VRA:     return rc->vra;
    case VOFA_SIG_VRB:     return rc->vrb;
    case VOFA_SIG_SWA:     return rc->swa;
    case VOFA_SIG_SWB:     return rc->swb;
    case VOFA_SIG_SWC:     return rc->swc;
    case VOFA_SIG_SWD:     return rc->swd;
#if APP_USE_CHASSIS
    case VOFA_SIG_DRIVE_STATE: return (float)drive_state(status, drive, now_ms);
    case VOFA_SIG_MISSED_TICKS: return (float)status->missed_ticks;
    case VOFA_SIG_VX:    return v->vx_m_s;
    case VOFA_SIG_VY:    return v->vy_m_s;
    case VOFA_SIG_W:     return v->w_rad_s;
    case VOFA_SIG_SPEED: return sqrtf(v->vx_m_s * v->vx_m_s + v->vy_m_s * v->vy_m_s);
    case VOFA_SIG_WHEEL_1:
    case VOFA_SIG_WHEEL_2:
    case VOFA_SIG_WHEEL_3:
    case VOFA_SIG_WHEEL_4: {
        /* 按绑定的轮序读取电机实测输出轴速度，不能用目标轮速代替反馈。 */
        unsigned index = signal - VOFA_SIG_WHEEL_1;
        if (index >= CHASSIS_WHEELS) return 0.0f;
        motor_axis_t axis = chassis_config.wheels[index].axis;
        motor_motion_t motion;
        return motor_read_motion(axis, now_ms, &motion) ? motion.velocity_rad_s : 0.0f;
    }
#if APP_USE_HWT101CT
    case VOFA_SIG_OMEGA_REF: return drive->heading.reference_rad_s;
    case VOFA_SIG_GYRO_Z: return status->heading_online ? status->heading.gyro_z_rad_s : 0.0f;
    case VOFA_SIG_YAW:
    case VOFA_SIG_TARGET_YAW: {
        if (!status->heading_online) return 0.0f;
        /* 原车失能时航向环重置到当前角度。 */
        if (signal == VOFA_SIG_YAW || !drive->running)
            return relative_degrees(status->heading.yaw_rad - status->heading_zero_rad);
#if APP_CHASSIS_DEFAULT
        return relative_degrees(drive->heading.target_rad);
#else
        return relative_degrees(drive->heading.target_rad - status->heading_zero_rad);
#endif
    }
#endif
#endif
    default: return 0.0f;
    }
}

void usb_vofa_tick(uint32_t ticks_1ms, uint32_t now_ms)
{
    static uint32_t last_tick, last_missed;
    /* 主循环刚发生漏拍时，留出完整的采样间隔给遥控接收和电机控制。 */
    uint32_t missed = Task_Status()->missed_ticks;
    if (missed != last_missed) {
        last_missed = missed;
        last_tick = ticks_1ms;
        return;
    }
    if (ticks_1ms - last_tick < APP_VOFA_PERIOD_MS) return;
    last_tick = ticks_1ms;
    /* 断线或上一帧未发完时，直接跳过采样、浮点运算和编码。 */
    if (!USB_TxReady()) return;
    float values[APP_VOFA_COUNT];
    for (unsigned i = 0; i < APP_VOFA_COUNT; ++i) {
        float value = sample(usb_vofa_channels[i], now_ms);
        values[i] = isfinite(value) ? value : 0.0f;
    }
    plotter_frame_t frame;
    if (vofa_encode(&frame, VOFA_TAIL, values, APP_VOFA_COUNT)) {
        /* serial_write 在 CDC 空闲时复制数据，忙或未枚举时直接丢弃本帧。 */
        (void)serial_write(SERIAL_USB, frame.data, frame.length);
    }
}
#endif
