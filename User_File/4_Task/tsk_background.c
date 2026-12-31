#include "tsk_background.h"

#include "app_options.h"
#include "bsp_board.h"
#include "bsp_w25q64.h"
#include "drv_serial.h"
#include "drv_wdg.h"
#include "sys_timestamp.h"
#include "tsk_motor.h"
#if APP_USE_USB_VOFA
#include "tsk_usb_vofa.h"
#endif
#if APP_USE_BMI088
#include "bsp_bmi088_heater.h"
#endif
#if APP_USE_CHASSIS
#include "tsk_chassis_action.h"
#endif
#include <stdio.h>

/* 下面的设备操作只在主循环执行。接收、控制和诊断共享同一份状态，
 * 定时中断只通知节拍，避免同时修改电机状态、阻塞通信或在中断中喂狗。 */
static task_status_t status;
#if APP_CHASSIS_DEFAULT
static bool failsafe_pending;
#endif
static uint32_t last_slow;
#if APP_USE_SBUS || APP_USE_HWT101CT
static uint32_t last_control_ms;
#endif
#if APP_USE_BMI088
static uint32_t last_imu, last_heater;
static bmi088_fusion_t fusion;
#endif

const task_status_t *Task_Status(void)
{
    return &status;
}

void Task_BackgroundInit(void)
{
    board_init();
#if APP_CHASSIS_DEFAULT
    /* 原车接收机和 HWT101CT 使用板载 5 V，电调单独供电。 */
    bsp_power_init(false, false, true);
#endif
    /* 先做带上电等待的器件检测，再开始接收。探测失败不阻断其他模块。 */
#if APP_USE_W25Q64
    status.flash_ready = w25q64_init();
#endif
#if APP_USE_BMI088
    status.imu_ready = bmi088_init() && bmi088_fusion_init(&fusion, NULL);
    status.imu_dma = status.imu_ready && bmi088_stream_start();
#endif
#if APP_USE_SERIAL
    status.serial_ready = serial_init();
#endif
#if APP_USE_CAN
    status.can_ready = can_init();
#endif
    last_slow = timestamp_ms();
#if APP_USE_BMI088
    last_imu = last_heater = last_slow;
#endif
#if APP_USE_SBUS || APP_USE_HWT101CT
    last_control_ms = last_slow;
#endif
}

#if APP_USE_CAN
static void receive_can(void)
{
    /* 每路限制单轮处理数量，繁忙的一路不能长时间阻塞另外两路。 */
    for (can_bus_t bus = CAN_BUS_1; bus < CAN_BUS_COUNT; ++bus) {
        if (!(APP_CAN_MASK & (1u << bus))) {
            continue;
        }
        can_rx_t rx;
        for (unsigned i = 0; i < 32u && can_read(bus, &rx); ++i) {
#if APP_MOTOR_COUNT
            motor_on_rx(bus, &rx);
#endif
            /* 非电机设备的 CAN 报文可继续在这里分发。 */
        }
    }
}
#endif

#if APP_USE_SBUS
static void receive_remote(uint32_t now)
{
    static uint32_t last_dropped;
    uint8_t bytes[64];
    uint32_t dropped = serial_rx_dropped(SERIAL_UART5);
#if APP_USE_REMOTE
    uint32_t timeout = remote_config.timeout_ms;
#else
    uint32_t timeout = SBUS_TIMEOUT_MS;
#endif
    if (dropped != last_dropped || now - last_control_ms >= timeout) {
        /* 发生积压时丢掉旧遥控帧，等下一帧重新同步。 */
        last_dropped = dropped;
        /* 丢弃残帧，保留上次有效帧的通道和时间戳，供离线诊断。 */
        status.remote.valid = false;
        status.remote.used = 0;
        status.remote.failsafe = false;
        status.remote.frame_lost = false;
        serial_discard_rx(SERIAL_UART5);
    }
    if (now - status.remote.last_good_ms >= timeout) {
        status.remote.valid = false;
    }
#if APP_USE_CHASSIS
    if (!status.remote.valid) {
        chassis_stop();
    }
#endif
    size_t len = serial_read(SERIAL_UART5, bytes, sizeof bytes);
    for (size_t i = 0; i < len; ++i) {
        if (sbus_feed(&status.remote, bytes[i], now)) {
#if APP_USE_REMOTE
            status.remote_online = remote_read(&remote_config, &status.remote, now, &status.controller);
#if APP_USE_CHASSIS
            if (!status.remote_online || !status.controller.enabled) {
                chassis_stop();
            }
#endif
#endif
        }
#if APP_USE_CHASSIS
        /* 同一批字节中随后出现好帧，也不能掩盖失控。 */
        if (!status.remote.valid) {
#if APP_CHASSIS_DEFAULT
            if (!status.remote.used && status.remote.failsafe) {
                failsafe_pending = true;
            }
#endif
            chassis_stop();
        }
#endif
    }
#if APP_USE_REMOTE
    if (!status.remote.valid) {
        /* 与 1 ms 控制任务共用同一套失联处理，保留 SWA 读数。 */
        status.remote_online = remote_read(&remote_config, &status.remote, now, &status.controller);
    }
#else
    status.remote_online = sbus_online(&status.remote, now);
#endif
}
#endif

#if APP_USE_HWT101CT
static void receive_heading(uint32_t now)
{
    static uint32_t last_dropped;
    static bool zero_set;
    uint8_t bytes[64];
    uint32_t dropped = serial_rx_dropped(SERIAL_UART7);
    if (dropped != last_dropped || now - last_control_ms >= HWT_TIMEOUT_MS) {
        last_dropped = dropped;
        status.heading = (hwt101ct_t){0};
        serial_discard_rx(SERIAL_UART7);
    }
    if (now - status.heading.yaw_ms >= HWT_TIMEOUT_MS) {
        status.heading.has_yaw = false;
    }
    if (now - status.heading.gyro_ms >= HWT_TIMEOUT_MS) {
        status.heading.has_gyro = false;
    }
#if APP_USE_CHASSIS
    if (chassis_config.heading && !hwt101ct_online(&status.heading, now)) {
        chassis_stop();
    }
#endif
    size_t len = serial_read(SERIAL_UART7, bytes, sizeof bytes);
    for (size_t i = 0; i < len; ++i) {
        hwt101ct_feed(&status.heading, bytes[i], now);
    }
    status.heading_online = hwt101ct_online(&status.heading, now);
    if (status.heading_online && !zero_set) {
        /* 用首次有效读数在 RAM 中建立零位，不改写模块 EEPROM。 */
        status.heading_zero_rad = status.heading.yaw_rad;
        zero_set = true;
    }
}
#endif

#if APP_USE_USB && !APP_USE_USB_VOFA
/* USB 虚拟串口发送一个 ? 可读状态。只响应查询，不接受解锁或运动命令。
 * 如需把 USB 交给上位机协议，替换此函数即可。 */
static void usb_diagnostics(uint32_t now)
{
    uint8_t data[32];
    size_t len = serial_read(SERIAL_USB, data, sizeof data);
    for (size_t i = 0; i < len; ++i) {
        if (data[i] != '?') {
            continue;
        }
        /* 同一类电机显示在线台数，保留原有单轴工程的 0/1 含义。 */
        unsigned dji = 0, dm = 0, ht = 0;
#if APP_MOTOR_COUNT
        for (unsigned axis = 0; axis < AXIS_COUNT; ++axis) {
            if (motor_online(axis, now)) {
                switch (motor_configs[axis].kind) {
                case MOTOR_DJI: ++dji; break;
                case MOTOR_HT: ++ht; break;
                case MOTOR_DM:
                case MOTOR_DM_GROUP: ++dm; break;
                }
            }
        }
#endif
        char reply[192];
        int n = snprintf(reply, sizeof reply,
            "DM02 H723 tick=%lu can=%d serial=%d imu=%d flash=%d bat_mV=%ld "
            "sbus=%d dji=%u dm=%u ht=%u missed=%lu\r\n",
            (unsigned long)now, status.can_ready, status.serial_ready, status.imu_valid,
            status.flash_ready, status.battery_valid ? (long)(status.battery_v * 1000.0f) : -1L,
            status.remote_online, dji, dm, ht, (unsigned long)status.missed_ticks);
        if (n > 0 && (size_t)n < sizeof reply) {
            (void)serial_write(SERIAL_USB, (const uint8_t *)reply, (size_t)n);
        }
        break;
    }
}
#endif

static void control_1ms(uint32_t now)
{
    status.key_pressed = board_key_pressed();
    /* 在这里接入自己的控制逻辑。默认只观察，不发 CAN、不自动供电或解锁。
     * 例如由独立的使能开关上升沿调用 motor_arm，运行时定期刷新目标。
     * 遥控失联、开关关闭或机构越限时应调用 motor_stop，不能自动恢复。 */
#if APP_MOTOR_COUNT
#if APP_USE_CHASSIS
#if APP_CHASSIS_DEFAULT
    /* 与原车 Remote_Read 一样，失控事件必须让控制任务看到至少一拍离线。
     * 后续好帧仍保留，下个节拍重新判断 SWA，不会因同批的关闭帧提前解锁。 */
    status.remote_online = remote_read(&remote_config, &status.remote, now, &status.controller)
                        && !failsafe_pending;
    failsafe_pending = false;
#endif
    chassis_tick(now);
#endif
    motor_tick(now);
#if APP_USE_CHASSIS
    chassis_check_motors();
#endif
#else
    (void)now;
#endif
}

#if APP_USE_BMI088
static void receive_imu(uint32_t now)
{
    if (!status.imu_ready) return;
    uint64_t gyro_us, accel_us;
    if (status.imu_dma) {
        if (!bmi088_stream_poll(&status.imu, &gyro_us, &accel_us)) {
            if (now - last_imu > 10u) status.imu_valid = status.attitude_valid = false;
            if (now - last_imu > 50u) {
                /* DRDY 未接或 DMA 故障时退回兼容轮询，不阻塞其他设备初始化。 */
                bmi088_stream_stop();
                status.imu_dma = false;
            }
            return;
        }
    } else {
        if (now - last_imu < 5u) return;
        last_imu = now;
        if (!bmi088_read(&status.imu)) {
            status.imu_valid = status.attitude_valid = false;
            return;
        }
        gyro_us = accel_us = timestamp_us();
    }
    last_imu = now;
    status.imu_valid = true;
    status.attitude_valid = bmi088_fusion_update(&fusion, &status.imu, gyro_us, accel_us);
    if (status.attitude_valid) status.attitude = fusion.attitude;
}
#endif

static void run_periodic(uint32_t ticks_1ms, uint32_t now)
{
    static uint32_t last_tick;
    uint32_t elapsed = ticks_1ms - last_tick;
    if (elapsed == 0u) {
        return;
    }
    /* 遇到阻塞只运行当下的一拍，不补发过期控制帧。无符号相减支持 tick 回绕。 */
    status.missed_ticks += elapsed - 1u;
    last_tick = ticks_1ms;
#if APP_USE_SBUS || APP_USE_HWT101CT
    last_control_ms = now;
#endif
    control_1ms(now);
#if APP_USE_USB_VOFA
    /* 使用本拍控制结果。USB 忙时跳帧，不能等待上位机或补发历史数据。 */
    usb_vofa_tick(ticks_1ms, now);
#endif

#if APP_USE_BMI088
    if (now - last_heater >= 128u) {
        last_heater = now;
        /* 本次直接核验电压和传感器时效，避免前台延迟后用缓存数据重新开启加热。 */
        status.battery_valid = board_battery_read(&status.battery_v);
        bool fresh = status.imu_valid && now - last_imu <= 10u;
        (void)bmi088_heater_update(fresh ? &status.imu : NULL,
                                   status.battery_valid ? status.battery_v : 0.0f);
    }
#endif
    if (now - last_slow >= 100u) {
        last_slow = now;
        status.battery_valid = board_battery_read(&status.battery_v);
        /* 只有主循环正常运行时才喂狗，不能放在 SysTick 中断中。 */
        IWDG_Independent_Feed();
    }
}

void Task_BackgroundPoll(uint32_t ticks_1ms)
{
#if APP_USE_SERIAL
    /* 首次挂接 DMA 可能失败，恢复后必须刷新状态。解锁仍由有效遥控帧和 SWA 决定。 */
    status.serial_ready = serial_poll();
#endif
#if APP_USE_CAN
    receive_can();
#endif
    uint32_t now = timestamp_ms();
#if APP_USE_SBUS
    receive_remote(now);
#endif
#if APP_USE_HWT101CT
    receive_heading(now);
#endif
    run_periodic(ticks_1ms, now);
#if APP_USE_BMI088
    receive_imu(now);
#endif
#if APP_USE_USB && !APP_USE_USB_VOFA
    usb_diagnostics(now);
#endif
}
