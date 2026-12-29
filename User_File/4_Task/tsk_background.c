#include "tsk_background.h"

#include "bsp_board.h"
#include "bsp_w25q64.h"
#include "drv_serial.h"
#include "iwdg.h"
#include "sys_timestamp.h"
#include "tsk_motor.h"
#include <stdio.h>

/* 下面的设备操作只在主循环执行。接收、控制和诊断共享同一份状态，
 * 定时中断只通知节拍，避免同时修改电机状态、阻塞通信或在中断中喂狗。 */
static task_status_t status;
static uint32_t last_control_ms, last_imu, last_slow;

const task_status_t *Task_Status(void)
{
    return &status;
}

void Task_BackgroundInit(void)
{
    board_init();
    /* 先做带上电等待的器件检测，再开始接收。探测失败不阻断其他模块。 */
    status.flash_ready = w25q64_init();
    status.imu_ready = bmi088_init();
    status.serial_ready = serial_init();
    status.can_ready = can_init();
    last_control_ms = last_imu = last_slow = timestamp_ms();
}

static void receive_can(void)
{
    /* 每路限制单轮处理数量，繁忙的一路不能长时间阻塞另外两路。 */
    for (can_bus_t bus = CAN_BUS_1; bus < CAN_BUS_COUNT; ++bus) {
        can_rx_t rx;
        for (unsigned i = 0; i < 32u && can_read(bus, &rx); ++i) {
            motor_on_rx(bus, &rx);
            /* 非电机设备的 CAN 报文可继续在这里分发。 */
        }
    }
}

static void receive_remote(uint32_t now)
{
    static uint32_t last_dropped;
    uint8_t bytes[64];
    uint32_t dropped = serial_rx_dropped(SERIAL_UART5);
    if (dropped != last_dropped || now - last_control_ms >= SBUS_TIMEOUT_MS) {
        /* 发生积压时丢掉旧遥控帧，等下一帧重新同步。 */
        last_dropped = dropped;
        status.remote = (sbus_t){0};
        serial_discard_rx(SERIAL_UART5);
    } else {
        size_t len = serial_read(SERIAL_UART5, bytes, sizeof bytes);
        for (size_t i = 0; i < len; ++i) {
            (void)sbus_feed(&status.remote, bytes[i], now);
        }
    }
    status.remote_online = sbus_online(&status.remote, now);
}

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
        char reply[192];
        int n = snprintf(reply, sizeof reply,
            "DM02 H723 tick=%lu can=%d serial=%d imu=%d flash=%d bat_mV=%ld "
            "sbus=%d dji=%d dm=%d ht=%d missed=%lu\r\n",
            (unsigned long)now, status.can_ready, status.serial_ready, status.imu_valid,
            status.flash_ready, status.battery_valid ? (long)(status.battery_v * 1000.0f) : -1L,
            status.remote_online, motor_online(AXIS_DJI, now), motor_online(AXIS_DM, now),
            motor_online(AXIS_HT, now), (unsigned long)status.missed_ticks);
        if (n > 0 && (size_t)n < sizeof reply) {
            (void)serial_write(SERIAL_USB, (const uint8_t *)reply, (size_t)n);
        }
        break;
    }
}

static void control_1ms(uint32_t now)
{
    status.key_pressed = board_key_pressed();
    /* 在这里接入自己的控制逻辑。默认只观察，不发 CAN、不自动供电或解锁。
     * 例如由独立的使能开关上升沿调用 motor_arm，运行时定期刷新目标。
     * 遥控失联、开关关闭或机构越限时应调用 motor_stop，不能自动恢复。 */
    motor_tick(now);
}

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
    last_control_ms = now;
    control_1ms(now);

    if (now - last_imu >= 5u) {
        last_imu = now;
        status.imu_valid = status.imu_ready && bmi088_read(&status.imu);
    }
    if (now - last_slow >= 100u) {
        last_slow = now;
        status.battery_valid = board_battery_read(&status.battery_v);
        /* 只有主循环正常运行时才喂狗，不能放在 SysTick 中断中。 */
        (void)HAL_IWDG_Refresh(&hiwdg1);
    }
}

void Task_BackgroundPoll(uint32_t ticks_1ms)
{
    serial_poll();
    receive_can();
    uint32_t now = timestamp_ms();
    receive_remote(now);
    run_periodic(ticks_1ms, now);
    usb_diagnostics(now);
}
