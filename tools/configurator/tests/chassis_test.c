/* 直接运行导出工程的主循环、SBUS、航向、四轮控制和电机任务。只替换板级 I/O。 */
#include "tsk_background.h"
#include "tsk_chassis_action.h"
#include "tsk_motor.h"
#include "drv_serial.h"
#include "bsp_board.h"
#include "sys_timestamp.h"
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
bool board_key_pressed(void) { return false; }
bool board_battery_read(float *v) { *v = 24; return true; }
bool serial_init(void) { return true; }
void serial_poll(void) {}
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

static void pack_sbus(uint8_t frame[25], const uint16_t channels[16], uint8_t flags)
{
    memset(frame, 0, 25);
    frame[0] = 0x0f;
    for (unsigned i = 0; i < 176; ++i) {
        frame[1+i/8] |= ((channels[i/11] >> (i%11)) & 1u) << (i%8);
    }
    frame[23] = flags;
}

static void remote_frame(bool enabled, int dy, uint8_t flags)
{
    uint16_t channels[16] = {1025, 1025 + dy, 1016, 1027, 250, 300,
                             enabled ? 1807 : 240, 240, 1024, 1807};
    assert(length[SERIAL_UART5] <= 25);
    pack_sbus(input[SERIAL_UART5] + length[SERIAL_UART5], channels, flags);
    length[SERIAL_UART5] += 25;
}

#if APP_USE_HWT101CT
static unsigned imu_mask = 3;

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
    assert(hwt101ct_online(&imu, now+49) && !hwt101ct_online(&imu, now+50));
    NEAR(imu.yaw_rad, PI/2);
    NEAR(imu.gyro_z_rad_s, -8.726646f);
    p[10] ^= 1;
    for (unsigned i = 0; i < 11; ++i) hwt101ct_feed(&imu, p[i], now+10);
    assert(imu.yaw_ms == now);
    length[SERIAL_UART7] = 0;

    chassis_heading_t loop = {0};
    float w;
    assert(chassis_heading_step(&chassis_config,&loop,false,0,1,0,0,0.001f,&w));
    NEAR(loop.target_rad, -0.001f);
    NEAR(w, 1.8f);
    assert(chassis_heading_step(&chassis_config,&loop,true,PI-0.04f,0,-PI+0.04f,0,0.001f,&w));
    NEAR(w, (0.08f - 0.017f) * 1.5f * 1.8f);
    assert(chassis_heading_step(&chassis_config,&loop,false,0,0,2,0,0.001f,&w));
    NEAR(loop.target_rad, 2.0f);
    NEAR(w, 0.0f);
    assert(!chassis_heading_step(&chassis_config,&loop,false,0,1,NAN,0,0.001f,&w));
    NEAR(w, 0.0f);
}
#endif

static void poll_ms(unsigned elapsed)
{
    now += elapsed;
    ticks += elapsed;
    pending = feedback_mask;
#if APP_USE_HWT101CT
    if (imu_mask & 1) wit_frame(0x53, 1234);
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
    assert(rc.enabled && rc.fixed_heading && !rc.neutral);
    NEAR(rc.x, 12.0f/730);
    NEAR(rc.y, 12.0f/730);
    NEAR(rc.turn, 1);
    NEAR(rc.heading_rad, 247.0f/247.168263f);
    remote_config_t custom = remote_config;
    custom.swa = 16;
    custom.swa_dir = -1;
    custom.left_x_dir = 1;
    custom.timeout_ms = 25;
    assert(remote_read(&custom, &s, now+24, &rc) && rc.enabled && rc.x < 0);
    assert(!remote_read(&custom, &s, now+25, &rc) && !rc.enabled && rc.x == 0);
    custom.swa = 0;
    assert(!remote_read(&custom, &s, now, &rc));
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
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    remote_frame(false, 0, 0);
    poll_ms(1);
    remote_frame(true, 200, 0); /* 未回中，回中后也不能自动解锁 */
    poll_ms(1);
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    assert(sent == 0);
    run();
    for (unsigned flag = 4; flag <= 8; flag *= 2) {
        remote_frame(true, 0, flag);
        remote_frame(true, 0, 0); /* 同批好帧不掩盖失联 */
        poll_ms(1);
        check_stop();
        assert(!memcmp(last.data, (uint8_t[8]){0}, 8));
        run();
    }
    ++dropped[SERIAL_UART5];
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    assert(!Task_Status()->remote_online);
    run();
    for (unsigned i=1; i<100; ++i) poll_ms(1);
    assert(chassis_status()->running);
    poll_ms(1);
    check_stop();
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
    imu_mask = 1; /* 一直有航向帧，但陀螺仪没有刷新 */
    for (unsigned i=0; i<50; ++i) poll_ms(1);
    check_stop();
    assert(!Task_Status()->heading_online);
    imu_mask = 3;
    remote_frame(true, 0, 0);
    poll_ms(1);
    check_stop();
    run();
#endif
    remote_frame(false, 0, 0);
    poll_ms(1);
    check_stop();
    puts("chassis: geometry, SBUS, CAN, watchdogs and re-arm OK");
    return 0;
}
