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

int main(void)
{
    assert(AXIS_COUNT == 11);
    for (unsigned i = 0; i < AXIS_COUNT; ++i) {
        assert(!motor_arm(i, 0));
    }
    motor_tick(1);
    assert(!sent[0] && !sent[1] && !sent[2]);
    arm(AXIS_LEFT, 1, -200);
    arm(AXIS_RIGHT, 1, 300);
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

    /* SDK 和 S2 均跨越毫秒回绕，分别检查查询与故障停机。 */
    uint32_t t = UINT32_MAX - 6;
    feedback(AXIS_WHEEL, t, 0x0e);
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
    puts("11 instances, group slots, stop isolation, modes and timeout OK");
    return 0;
}
