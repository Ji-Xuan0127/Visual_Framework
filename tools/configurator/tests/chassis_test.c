/* 直接运行导出工程的主循环、SBUS、航向、四轮控制和电机任务。只替换板级 I/O。 */
#include "tsk_background.h"
#include "tsk_chassis_action.h"
#include "tsk_motor.h"
#include "drv_serial.h"
#include "bsp_board.h"
#include "sys_timestamp.h"
#include "sbus_test_frame.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265359f
#define NEAR(a, b) assert(fabsf((a) - (b)) < 0.0001f)

static uint32_t now = UINT32_MAX - 20, ticks;
static uint8_t input[SERIAL_PORT_COUNT][128];
static size_t length[SERIAL_PORT_COUNT];
static uint32_t dropped[SERIAL_PORT_COUNT];
static can_frame_t last;
static unsigned sent, feedback_mask = 15, pending;
static bool busy, bus_off;

uint32_t timestamp_ms(void) { return now; }
void board_init(void) {}
#if APP_CHASSIS_DEFAULT
static bool power_5v;
void bsp_power_init(bool a, bool b, bool c)
{
    assert(!a && !b && c);
    power_5v = c;
}
#endif
bool board_key_pressed(void) { return false; }
bool board_battery_read(float *v) { *v = 24; return true; }
bool serial_init(void) { return true; }
bool serial_poll(void) { return true; }
uint32_t serial_rx_dropped(serial_port_t port) { return dropped[port]; }
void serial_discard_rx(serial_port_t port) { length[port] = 0; }

size_t serial_read(serial_port_t port, uint8_t *out, size_t capacity)
{
    assert(port == SERIAL_UART5 || (APP_USE_HWT101CT && port == SERIAL_UART7));
    size_t n = length[port];
    assert(n <= capacity);
    memcpy(out, input[port], n);
    length[port] = 0;
    return n;
}

bool can_init(void) { return true; }
bool can_get_stats(can_bus_t bus, can_stats_t *stats)
{
    assert(bus == CAN_BUS_1);
    *stats = (can_stats_t){.bus_off = bus_off};
    return true;
}

bool can_read(can_bus_t bus, can_rx_t *rx)
{
    assert(bus == CAN_BUS_1);
    for (unsigned i = 0; i < 4; ++i) {
        if (pending & (1u << i)) {
            pending &= ~(1u << i);
            *rx = (can_rx_t){.received_ms = now, .frame = {.id = 0x201 + i, .len = 8}};
            return true;
        }
    }
    return false;
}

bool can_send(can_bus_t bus, const can_frame_t *frame)
{
    assert(bus == CAN_BUS_1 && frame->len == 8 && frame->id == 0x200);
    if (busy || bus_off) return false;
    ++sent;
    last = *frame;
    return true;
}

static void sticks(bool enabled, int dy, uint16_t right_x, int right_dy, uint16_t swb, uint8_t flags)
{
    uint16_t channels[16] = {right_x, 1025 + dy, 1016 + right_dy, 1027, 250, 300,
                             enabled ? 1807 : 240, swb, 1024, 1807};
    assert(length[SERIAL_UART5] <= 25);
    pack_sbus(input[SERIAL_UART5] + length[SERIAL_UART5], channels, flags);
    length[SERIAL_UART5] += 25;
}

static void remote_frame(bool enabled, int dy, uint8_t flags)
{
    sticks(enabled, dy, 1025, 0, 240, flags);
}

#if APP_USE_HWT101CT
static unsigned imu_mask = 3;
static int16_t yaw_raw = 1234;

static void wit_frame(uint8_t type, int16_t data)
{
    uint8_t frame[11] = {0x55, type, 0,0,0,0, (uint8_t)data, (uint16_t)data >> 8, 0,0,0};
    for (unsigned i = 0; i < 10; ++i) frame[10] += frame[i];
    memcpy(input[SERIAL_UART7] + length[SERIAL_UART7], frame, 11);
    length[SERIAL_UART7] += 11;
}

static void test_heading(void)
{
    hwt101ct_t imu = {0};
    wit_frame(0x53, 16384);
    wit_frame(0x52, -8192);
    uint8_t *p = input[SERIAL_UART7];
    /* 前缀噪声和坏校验之后，可重新找到下一帧。 */
    hwt101ct_feed(&imu, 0x55, now);
    hwt101ct_feed(&imu, 0x55, now);
    for (unsigned i = 0; i < 22; ++i) {
        if (i == 11) assert(!hwt101ct_online(&imu, now));
        hwt101ct_feed(&imu, p[i], now);
    }
    assert(hwt101ct_online(&imu, now+HWT_TIMEOUT_MS-1) && !hwt101ct_online(&imu, now+HWT_TIMEOUT_MS));
    NEAR(imu.yaw_rad, PI/2);
    NEAR(imu.gyro_z_rad_s, -8.726646f);
    p[10] ^= 1;
    for (unsigned i = 0; i < 11; ++i) hwt101ct_feed(&imu, p[i], now+10);
    assert(imu.yaw_ms == now);
    length[SERIAL_UART7] = 0;

    chassis_heading_t loop = {0};
    float w;
    assert(chassis_heading_step(&chassis_config,&loop,PI-0.04f,-PI+0.04f,0,&w));
    NEAR(w, (0.08f - 0.017f) * 1.5f * 1.8f);
    assert(chassis_heading_step(&chassis_config,&loop,PI+0.04f,PI-0.04f,0,&w));
    NEAR(loop.target_rad, -PI+0.04f);
    NEAR(w, -(0.08f - 0.017f) * 1.5f * 1.8f);
    assert(chassis_heading_step(&chassis_config,&loop,2,2.01f,0,&w));
    NEAR(w, 0.0f);
    assert(chassis_heading_step(&chassis_config,&loop,2,2,-0.5f,&w));
    NEAR(w, -0.4f);
    assert(chassis_heading_step(&chassis_config,&loop,2,0,0,&w));
    NEAR(w, -chassis_config.w_max_rad_s);
    assert(!chassis_heading_step(&chassis_config,&loop,NAN,0,0,&w));
    NEAR(w, 0.0f);
    assert(!chassis_heading_step(&chassis_config,&loop,0,NAN,0,&w));
    NEAR(w, 0.0f);
}
#endif

static void poll_ms(unsigned elapsed)
{
    now += elapsed;
    ticks += elapsed;
    pending = feedback_mask;
#if APP_USE_HWT101CT
    if (imu_mask & 1) wit_frame(0x53, yaw_raw);
    if (imu_mask & 2) wit_frame(0x52, 0);
#endif
    Task_BackgroundPoll(ticks);
}

static void check_stop(void)
{
    assert(!chassis_status()->armed && !chassis_status()->running);
    for (unsigned i = 0; i < 4; ++i) {
        assert(!motor_armed(i));
        NEAR(chassis_status()->wheel_rad_s[i], 0.0f);
    }
}

static void test_right_stick(void)
{
#if APP_CHASSIS_DEFAULT
    /* 旧车只看 SWA 边沿。右 Y 在 15 刻度以内仍直接指定航向。 */
    assert(power_5v && sent > 0 && !memcmp(last.data, (uint8_t[8]){0}, 8));
    sticks(true, 730, 2047, 0, 2047, 0);
    poll_ms(1);
    const chassis_status_t *s = chassis_status();
    assert(s->running);
    for (unsigned i=0; i<4; ++i) {
        int sign = i<2 ? 1 : -1;
        NEAR(s->wheel_rad_s[i], sign * 3.42f * 0.70710678f / 0.076f);
        assert((int16_t)(last.data[2*i]<<8 | last.data[2*i+1]) == sign * 5461);
    }
    uint32_t good = Task_Status()->remote.last_good_ms;
    remote_frame(true, 0, 4);
    poll_ms(1);
    assert(s->running && Task_Status()->remote.last_good_ms == good);
    for (int i=0; i<2; ++i) {
        sticks(true, 0, i ? 0 : 2047, 12, i ? 0 : 2047, 0);
        poll_ms(1);
        NEAR(s->heading.target_rad, 12.0f / 4.3139f * PI / 180.0f);
        assert(s->command.w_rad_s < 0);
    }
    remote_frame(false, 0, 0);
    poll_ms(1);
    check_stop();
    assert(!memcmp(last.data, (uint8_t[8]){0}, 8));
#else
    /* 右 X 打满、SWB 任意档都不应阻止解锁。右 Y 只在定角时要求回中。 */
    sticks(false, 0, 0, 0, 2047, 0);
    poll_ms(1);
    assert(chassis_status()->ready);
    sticks(true, 0, 2047, 15, 0, 0);
    poll_ms(1);
    if (chassis_config.heading) {
        check_stop();
        sticks(true, 0, 0, 0, 2047, 0);
        poll_ms(1);
        check_stop(); /* 使能时未回中，必须重新切 SWA */
        sticks(false, 0, 2047, 0, 0, 0);
        poll_ms(1);
    } else {
        assert(chassis_status()->running);
        NEAR(chassis_status()->command.w_rad_s, 0.0f);
    }
    sticks(true, 0, 0, -14, 2047, 0);
    poll_ms(1);
    const chassis_status_t *s = chassis_status();
    assert(s->running && Task_Status()->controller.neutral);
    NEAR(s->command.w_rad_s, 0.0f);
    const float delta = 124.0f / 247.168263f;
    const float w = chassis_config.heading ? -(delta - 0.017f) * 1.5f * 1.8f : 0.0f;
    /* 同一角度反复输入不累积，跨过 SWB 阈值也不改变目标或轮速。 */
    for (int i=0; i<20; ++i) {
        sticks(true, 0, i%2 ? 0 : 2047, 124, (i%3)*1023+1, 0);
        poll_ms(1);
        assert(s->running && !Task_Status()->controller.neutral);
        NEAR(s->command.w_rad_s, w);
        for (unsigned j=0; j<4; ++j) {
            NEAR(s->wheel_rad_s[j], w * 353.88f / 76.0f * chassis_config.wheels[j].direction);
        }
    }
#if APP_USE_HWT101CT
    if (chassis_config.heading) {
        float zero = 1234 * PI / 32768.0f;
        NEAR(Task_Status()->heading_zero_rad, zero);
        NEAR(s->heading.target_rad, zero + delta);
        yaw_raw += 5233; /* 车身转到目标附近，保持摇杆不动，角速度应归零 */
        poll_ms(1);
        NEAR(s->command.w_rad_s, 0.0f);
        remote_frame(true, 0, 0);
        poll_ms(1);
        NEAR(s->heading.target_rad, zero);
        assert(s->command.w_rad_s > 0); /* 回中要求转回零位 */
        yaw_raw = 1234;
    }
#endif
    sticks(true, 0, 2047, -124, 0, 0);
    poll_ms(1);
    NEAR(s->command.w_rad_s, -w);
    sticks(true, 365, 0, -124, 2047, 0);
    poll_ms(1);
    NEAR(s->command.vy_m_s, 0.5f * chassis_config.v_max_m_s);
    NEAR(s->command.w_rad_s, -w);
    remote_frame(false, 0, 0);
    poll_ms(1);
    check_stop();
#endif
}

static void run(void)
{
    for (unsigned i = 0; i < 3; ++i) {
        remote_frame(false, 0, 0);
        poll_ms(1);
    }
    assert(chassis_status()->ready);
    remote_frame(true, 0, 0);
    poll_ms(1);
    assert(chassis_status()->running);
    remote_frame(true, 730, 0);
    unsigned before = sent;
    poll_ms(1);
    assert(sent == before + 1 && chassis_status()->running);
    float expected = fminf(3.42f * 0.70710678f / 0.076f, motor_configs[2].limit);
    for (unsigned i = 0; i < 4; ++i) {
        int sign = (i < 2 ? 1 : -1) * chassis_config.wheels[i].direction;
        NEAR(chassis_status()->wheel_rad_s[i], sign * expected);
        int16_t raw = (int16_t)((last.data[2*i] << 8) | last.data[2*i+1]);
        assert(sign * raw > 0 && abs(raw) <= 5462);
    }
}

static void test_remote(void)
{
    sbus_t s = {0};
    remote_control_t rc;
    uint16_t channels[16] = {1755,1037,1263,1015,255,266,1807,1807,1050,250,1,2,3,4,5,6};
    uint8_t frame[25];
    pack_sbus(frame, channels, 3);
    for (int i = 0; i < 25; ++i) assert(sbus_feed(&s, frame[i], now) == (i == 24));
    assert(s.ch17 && s.ch18 && !memcmp(channels, s.channels, sizeof channels));
    assert(remote_read(&remote_config, &s, now, &rc));
    assert(rc.right_x == 1755 && rc.left_y == 1037 && rc.right_y == 1263 && rc.left_x == 1015);
    assert(rc.vra == 255 && rc.vrb == 266 && rc.swc == 1050 && rc.swd == 250);
    assert(rc.enabled && rc.swb == 1807 && !rc.neutral);
    NEAR(rc.x, 12.0f/730);
    NEAR(rc.y, 12.0f/730);
    NEAR(rc.heading_rad, 247.0f/247.168263f);
#if APP_CHASSIS_DEFAULT
    s.channels[6] = 1024;
    assert(remote_read(&remote_config, &s, now, &rc) && rc.released && !rc.enabled);
#else
    remote_config_t custom = remote_config;
    custom.swa = 16;
    custom.swa_dir = -1;
    custom.left_x_dir = 1;
    custom.right_y = 15;
    custom.right_y_mid = 105;
    custom.right_y_dir = -1;
    custom.angle_scale = 200;
    custom.timeout_ms = 25;
    assert(remote_read(&custom, &s, now+24, &rc) && rc.enabled && rc.x < 0);
    NEAR(rc.heading_rad, 0.5f);
    assert(!remote_read(&custom, &s, now+25, &rc) && !rc.enabled && rc.x == 0);
    assert(rc.swa == channels[15] && !rc.released);
    NEAR(rc.heading_rad, 0.0f);
    custom.swa = 0;
    assert(!remote_read(&custom, &s, now, &rc));
#endif
}

static void test_geometry(void)
{
    chassis_config_t cfg = chassis_config;
    cfg.wheel_distance_mm = 200;
    cfg.wheel_radius_mm = 100;
    cfg.v_max_m_s = 1;
    cfg.w_max_rad_s = 2;
    float wheel[4];
    assert(chassis_solve(&cfg, (chassis_speed_t){0,0,10}, wheel));
    for (unsigned i=0; i<4; ++i) NEAR(wheel[i], 4);
    assert(chassis_solve(&cfg, (chassis_speed_t){1,1,0}, wheel));
    NEAR(wheel[0], 10);
    NEAR(wheel[1], 0);
    NEAR(wheel[2], -10);
    NEAR(wheel[3], 0);
    cfg.wheel_max_rad_s = 7;
    assert(chassis_solve(&cfg, (chassis_speed_t){1,1,2}, wheel));
    NEAR(wheel[0], 7);
    NEAR(wheel[1], 2);
    NEAR(wheel[2], -3);
    NEAR(wheel[3], 2);
    assert(!chassis_solve(&cfg, (chassis_speed_t){NAN,0,1}, wheel));
    cfg.wheel_radius_mm = 0;
    assert(!chassis_solve(&cfg, (chassis_speed_t){0,0,1}, wheel));
    for (unsigned i=0; i<4; ++i) NEAR(wheel[i], 0);
}

int main(void)
{
    test_geometry();
    test_remote();
#if APP_USE_HWT101CT
    test_heading();
#endif
    Task_BackgroundInit();
    poll_ms(1);
    assert(Task_Status()->controller.swa == 0 && !Task_Status()->controller.released);
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    remote_frame(false, 0, 0);
    poll_ms(1);
#if !APP_CHASSIS_DEFAULT
    remote_frame(true, 200, 0); /* 未回中，回中后也不能自动解锁 */
    poll_ms(1);
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    assert(sent == 0);
#endif
    test_right_stick();
    run();
    for (unsigned flag = 4; flag <= 8; flag *= 2) {
#if APP_CHASSIS_DEFAULT
        if (flag == 4) continue; /* 原车丢帧等待 100 ms，失控立即停。 */
#endif
        remote_frame(true, 0, flag);
        remote_frame(true, 0, 0); /* 同批好帧不掩盖失联 */
        poll_ms(1);
        check_stop();
#if APP_CHASSIS_DEFAULT
        assert(!Task_Status()->remote_online);
#endif
        assert(!memcmp(last.data, (uint8_t[8]){0}, 8));
        run();
    }
    ++dropped[SERIAL_UART5];
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    assert(!Task_Status()->remote_online);
    assert(Task_Status()->controller.swa == 1807 && !Task_Status()->controller.enabled);
    assert(!Task_Status()->controller.released && Task_Status()->controller.y == 0);
    run();
    for (unsigned i=1; i<100; ++i) poll_ms(1);
    assert(chassis_status()->running);
    poll_ms(1);
    check_stop();
    assert(Task_Status()->controller.swa == 1807 && !Task_Status()->controller.enabled);
    assert(!Task_Status()->controller.released && Task_Status()->controller.y == 0);
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    run();
    feedback_mask = 13;
    for (unsigned i=0; i<50; ++i) poll_ms(1);
    check_stop();
    feedback_mask = 15;
    run();
    busy = true;
    poll_ms(1);
    check_stop();
    busy = false;
    run();
    bus_off = true;
    poll_ms(1);
    check_stop();
    bus_off = false;
    run();
    poll_ms(20);
    check_stop();
    run();
#if APP_USE_HWT101CT
    /* 定角依赖两类帧。单独读取 HWT 时，传感器离线不影响仅平移的底盘。 */
    for (unsigned mask=1; mask<=2; ++mask) {
        sticks(true, 0, 0, 124, 2047, 0);
        poll_ms(1);
        imu_mask = mask;
        for (unsigned i=1; i<HWT_TIMEOUT_MS; ++i) poll_ms(1);
        assert(chassis_status()->running && Task_Status()->heading_online);
        poll_ms(1);
        assert(!Task_Status()->heading_online);
        if (chassis_config.heading) check_stop();
        else assert(chassis_status()->running);
        imu_mask = 3;
        remote_frame(true, 0, 0);
        poll_ms(1);
        assert(Task_Status()->heading_online);
        if (chassis_config.heading) check_stop();
        run();
    }
#endif
    remote_frame(false, 0, 0);
    poll_ms(1);
    check_stop();
    puts("chassis: geometry, SBUS, right-Y heading, reserved channels, CAN, watchdogs and re-arm OK");
    return 0;
}
