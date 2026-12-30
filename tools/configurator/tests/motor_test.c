/* 直接编译导出工程的协议和任务源码，模拟发送接口，不连接任何真实执行器。 */
#include "tsk_motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static can_frame_t frames[CAN_BUS_COUNT];
static unsigned sent[CAN_BUS_COUNT];
static bool busy;

bool can_send(can_bus_t bus, const can_frame_t *frame)
{
    if (busy) {
        return false;
    }
    ++sent[bus];
    frames[bus] = *frame;
    return true;
}

static void feedback(motor_axis_t axis, uint32_t now, uint8_t first)
{
    const motor_config_t *cfg = &motor_configs[axis];
    can_rx_t rx = {.received_ms = now, .frame = {
        .len = 8, .id = cfg->rx_id, .extended = cfg->rx_id > 0x7FF, .data = {first}
    }};
    motor_on_rx(cfg->bus, &rx);
}

static void arm(motor_axis_t axis, uint32_t now, float value)
{
    feedback(axis, now, 0);
    assert(motor_arm(axis, now));
    assert(motor_set_target(axis, value, now));
}

static void angular_units(void)
{
    dji_feedback_t dji = {0};
    dji_config_t config = {.model = DJI_M3508, .id = 1, .gear_ratio = 2.0f};
    can_frame_t frame = {.id = 0x201, .len = 8, .data = {0, 0, 0xff, 0xc4}};
    assert(dji_decode(&config, &frame, &dji));
    assert(fabsf(dji.velocity_rad_s + 3.14159265f) < 1e-5f); /* -60，减速比 2 */
    frame.data[0] = 8; /* 2048 个刻度，转子 +π/2 */
    assert(dji_decode(&config, &frame, &dji));
    assert(fabsf(dji.position_rad - 0.78539816f) < 1e-5f);
    config.gear_ratio = 0;
    assert(dji_decode(&config, &frame, &dji));
    assert(fabsf(dji.velocity_rad_s + 6.28318531f / DJI_M3508_RATIO) < 1e-5f);
    config.gear_ratio = NAN;
    assert(!dji_decode(&config, &frame, &dji));

    frame.id = 0x301;
    frame.data[2] = 0x17;
    frame.data[3] = 0x70; /* 6000 个速度刻度，即 2π rad/s */
    dm_group_feedback_t group;
    assert(dm_group_decode(1, &frame, &group));
    assert(fabsf(group.velocity_rad_s - 6.28318531f) < 1e-5f);
    assert(fabsf(group.position_rad - 1.57079633f) < 1e-5f);
}

int main(void)
{
    angular_units();
    assert(AXIS_COUNT == 11);
    motor_motion_t motion = {1.0f, 1.0f};
    assert(!motor_read_motion(AXIS_COUNT, 0, &motion));
    assert(!motion.position_rad && !motion.velocity_rad_s);
    assert(!motor_read_motion(AXIS_LEFT, 0, &motion));
    for (unsigned i = 0; i < AXIS_COUNT; ++i) {
        assert(!motor_arm(i, 0));
    }
    motor_tick(1);
    assert(!sent[0] && !sent[1] && !sent[2]);
    arm(AXIS_LEFT, 1, -1);
    arm(AXIS_RIGHT, 1, 300);
    assert(motor_read_motion(AXIS_LEFT, 1, &motion));
    assert(!motion.position_rad && !motion.velocity_rad_s);
    motor_tick(2);
    assert(sent[0] == 1 && frames[0].id == 0x200);
    assert(!memcmp(frames[0].data, (uint8_t[]){0xff,0x38,1,0x2c,0,0,0,0}, 8));
    motor_stop(AXIS_LEFT);
    motor_tick(3);
    assert(sent[0] == 2 && !memcmp(frames[0].data, (uint8_t[]){0,0,1,0x2c,0,0,0,0}, 8));
    assert(!motor_armed(AXIS_LEFT) && motor_armed(AXIS_RIGHT));
    busy = true;
    motor_tick(4);
    assert(!motor_armed(AXIS_RIGHT));
    busy = false;
    motor_tick(5);
    motor_tick(6);
    motor_tick(7);
    assert(!memcmp(frames[0].data, (uint8_t[8]){0}, 8));

    /* 四种传统达妙模式，反馈和使能均为实例级。 */
    const uint32_t ids[] = {1, 0x102, 0x203, 0x304};
    for (unsigned n = 0; n < 4; ++n) {
        motor_axis_t axis = AXIS_PITCH + n;
        uint32_t now = 100 + n * 50;
        assert(motor_probe(axis) && frames[1].id == 0x7ff);
        feedback(axis, now, n + 1);
        assert(motor_read_motion(axis, now, &motion));
        /* MIT 使用 0x7fff / 0x7ff 中点，零编码比负满幅少一格。 */
        assert(motion.position_rad == -12.5f * (32767.0f / 32768.0f));
        assert(motion.velocity_rad_s == -25.0f * (2047.0f / 2048.0f));
        assert(motor_arm(axis, now));
        assert(frames[1].id == ids[n] && frames[1].data[7] == 0xfc);
        assert(!motor_set_target(axis, 0.1f, now));
        feedback(axis, now + 1, 0x11 + n);
        assert(motor_feedback_at(axis)->dm.status == DM_STATUS_ENABLED);
        assert(motor_set_target(axis, 0.1f, now + 1));
        motor_tick(now + 1);
        assert(frames[1].id == ids[n] && frames[1].len == (n == 2 ? 4 : 8));
        if (n == 0) {
            assert(frames[1].data[7] == 0x13 && frames[1].data[0] == 0x7f);
        }
        if (n == 2) {
            feedback(axis, now + 2, 0xb3);
            assert(!motor_armed(axis));
        }
        motor_tick(now + 21);
        assert(!motor_armed(axis) && frames[1].data[7] == 0xfd);
        motor_tick(now + 22);
        motor_tick(now + 23);
    }

    /* 一拖四的电流刻度使用小端序，不与大疆分组混用。 */
    arm(AXIS_A, 500, 0.1f);
    arm(AXIS_B, 500, 0.5f);
    motor_tick(501);
    assert(sent[2] == 1 && frames[2].id == 0x3fe);
    assert(frames[2].data[0] != 0 && frames[2].data[6] != 0);
    motor_stop(AXIS_A);
    motor_tick(502);
    assert(!frames[2].data[0] && !frames[2].data[1] && frames[2].data[6]);
    assert(!motor_set_target(AXIS_B, NAN, 502));
    motor_tick(503);
    motor_tick(504);
    motor_tick(505);

    /* 模拟主循环停顿 50 ms 后先处理接收队列。不能跨空档推断编码器圈数。 */
    feedback(AXIS_C, 600, 0x0f);
    feedback(AXIS_C, 601, 0x11);
    assert(motor_configs[AXIS_C].group_ctrl->total_ticks == 0x1100);
    feedback(AXIS_C, 651, 0x11);
    assert(motor_configs[AXIS_C].group_ctrl->total_ticks == 0x1100 - 8192);
    assert(motor_read_motion(AXIS_C, 651, &motion));
    assert(motion.position_rad == motor_configs[AXIS_C].group_ctrl->position_rad);
    assert(!motor_read_motion(AXIS_C, 701, &motion) && !motion.position_rad);

    /* SDK 和 S2 均跨越毫秒回绕，分别检查查询与故障停机。 */
    uint32_t t = UINT32_MAX - 6;
    feedback(AXIS_WHEEL, t, 0x0e);
    assert(motor_read_motion(AXIS_WHEEL, t, &motion));
    assert(!motion.position_rad && !motion.velocity_rad_s);
    assert(motor_arm(AXIS_WHEEL, t));
    assert(motor_set_target(AXIS_WHEEL, 0.2f, t));
    motor_tick(t + 10);
    assert(frames[2].extended && frames[2].id == 0x18001 && frames[2].data[0] == 0x1c);
    for (unsigned i = 10; i < 50; i += 10) {
        assert(motor_set_target(AXIS_WHEEL, 0.2f, t + i));
        motor_tick(t + i);
    }
    motor_tick(t + 50);
    assert(!motor_armed(AXIS_WHEEL) && frames[2].data[0] == 1);
    motor_tick(t + 51);
    motor_tick(t + 52);
    arm(AXIS_JOINT, 1000, 0.5f);
    unsigned previous = sent[2];
    motor_tick(1010);
    assert(sent[2] == previous + 2 && frames[2].extended && frames[2].id == 0x8002);
    /* 真实反馈非零时，用同一输出轴速度作目标应得到零控制量。再加 1 rad/s，
     * Kp=200 时控制刻度为 200，不允许在控制环内重复换算减速比。 */
    can_rx_t sample = {.received_ms = 1100, .frame = {.id = 0x201, .len = 8, .data = {0,0,0,60}}};
    motor_on_rx(CAN_BUS_1, &sample);
    assert(motor_read_motion(AXIS_LEFT, 1100, &motion));
    assert(fabsf(motion.velocity_rad_s - 6.28318531f / DJI_M3508_RATIO) < 1e-5f);
    assert(motor_arm(AXIS_LEFT, 1100));
    assert(motor_set_target(AXIS_LEFT, motion.velocity_rad_s, 1100));
    previous = sent[0];
    motor_tick(1101);
    assert(sent[0] == previous + 1 && !memcmp(frames[0].data, (uint8_t[8]){0}, 8));
    assert(motor_set_target(AXIS_LEFT, motion.velocity_rad_s + 1.0f, 1102));
    motor_tick(1102);
    assert(frames[0].data[0] == 0 && frames[0].data[1] == 200);
    puts("11 instances, group slots, stop isolation, angular units, modes and timeout OK");
    return 0;
}
