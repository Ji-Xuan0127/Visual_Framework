#include "tsk_motor.h"
#include <assert.h>
#include <math.h>
#include <string.h>

/* 用主机记录最后一次提交给 HAL 的请求，验证任务层跨总线路由与保护动作。 */
static can_frame_t last;
static can_bus_t last_bus;
static unsigned sent;
static bool busy;

bool can_send(can_bus_t bus, const can_frame_t *frame)
{
    if (busy) {
        return false;
    }
    ++sent;
    last = *frame;
    last_bus = bus;
    return true;
}

static void test_boot_and_dji(void)
{
    can_rx_t rx = {.frame = {.id = 0x201, .len = 8, .data = {0x1F, 0xFF}}};
    for (unsigned i = 0; i < AXIS_COUNT; ++i) {
        assert(!motor_arm((motor_axis_t)i, 0));
        assert(!motor_set_target((motor_axis_t)i, 0.1f, 0));
    }
    motor_on_rx(CAN_BUS_2, &rx);
    assert(!motor_online(AXIS_DJI, 0));
    motor_on_rx(CAN_BUS_3, &rx);
    motor_tick(0);
    assert(sent == 0 && motor_online(AXIS_DJI, 0));
    assert(motor_arm(AXIS_DJI, 0));
    assert(motor_set_target(AXIS_DJI, -200, 0));
    motor_tick(1);
    assert(sent == 1 && last_bus == CAN_BUS_3 && last.id == 0x200);
    assert(last.data[0] == 0xFF && last.data[1] == 0x38);
    /* 有反馈但目标已经过期，不能重用之前的电流。 */
    motor_tick(20);
    assert(!motor_armed(AXIS_DJI) && !memcmp(last.data, (uint8_t[8]){0}, 8));
    assert(!motor_arm(AXIS_DJI, 20));
    motor_tick(21);
    motor_tick(22);
    assert(!motor_set_target(AXIS_DJI, 0, 22));
    assert(motor_arm(AXIS_DJI, 22));
    assert(!motor_set_target(AXIS_DJI, NAN, 22));
    motor_tick(23);
    motor_tick(24);
    motor_tick(25);
    motor_tick(50);
    assert(!motor_online(AXIS_DJI, 50));
    rx.received_ms = 55;
    rx.frame.data[0] = rx.frame.data[1] = 0;
    motor_on_rx(CAN_BUS_3, &rx);
    assert(!motor_armed(AXIS_DJI) && motor_feedback()->dji.travel_ticks == 0);
}

static void test_dm(void)
{
    can_rx_t rx = {.received_ms = 100, .frame = {.id = 0, .len = 8, .data = {1}}};
    assert(motor_probe(AXIS_DM) && last.id == 0x7FF && last_bus == CAN_BUS_2);
    motor_on_rx(CAN_BUS_2, &rx);
    assert(motor_arm(AXIS_DM, 100) && last.id == 1 && last.data[7] == 0xFC);
    assert(!motor_set_target(AXIS_DM, 0.1f, 100)); /* 未收到使能确认 */
    rx.frame.data[0] = 0x11;
    rx.received_ms = 101;
    motor_on_rx(CAN_BUS_2, &rx);
    assert(motor_set_target(AXIS_DM, 0.1f, 101));
    motor_tick(101);
    assert(last.id == 1 && last.data[0] == 0x7F && last.data[7] == 0x13);
    rx.frame.data[0] = 0xB1;
    rx.received_ms = 102;
    motor_on_rx(CAN_BUS_2, &rx);
    assert(!motor_armed(AXIS_DM));
    busy = true;
    motor_tick(102);
    busy = false;
    motor_tick(103);
    assert(last.id == 1 && last.data[7] == 0xFD);
    motor_tick(104);
    motor_tick(105);
    assert(!motor_arm(AXIS_DM, 105)); /* 禁止自动清错 */
}

static void test_ht(void)
{
    const uint32_t t = UINT32_MAX - 5u;
    can_rx_t rx = {.received_ms = t,
                   .frame = {.id = 0x10100, .extended = true, .len = 8, .data = {0x0E, 2}}};
    assert(motor_probe(AXIS_HT) && last_bus == CAN_BUS_1 && last.id == 0x18001 && last.extended);
    motor_on_rx(CAN_BUS_1, &rx);
    assert(motor_feedback()->ht_fault && !motor_arm(AXIS_HT, t));
    rx.frame.data[1] = 0;
    motor_on_rx(CAN_BUS_1, &rx);
    assert(motor_arm(AXIS_HT, t));
    unsigned start = sent;
    assert(motor_set_target(AXIS_HT, 0.2f, t));
    motor_tick(t + 9u);
    assert(sent == start);
    motor_tick(t + 10u);
    assert(sent == start + 1 && last.data[0] == 0x1C && last.id == 0x18001);
    for (uint32_t i = 10; i < 50; i += 10) {
        assert(motor_set_target(AXIS_HT, 0.2f, t + i));
        motor_tick(t + i);
    }
    /* 即使持续给目标，50 ms 收不到反馈也必须停机。 */
    motor_tick(t + 50u);
    assert(!motor_armed(AXIS_HT) && !motor_online(AXIS_HT, t + 50u));
    assert(last.data[0] == 1 && last.data[1] == 0x0E);
    rx.received_ms = t + 51u;
    motor_on_rx(CAN_BUS_1, &rx);
    motor_tick(t + 51u);
    motor_tick(t + 52u);
    assert(!motor_set_target(AXIS_HT, 0.2f, t + 52u));
    assert(motor_arm(AXIS_HT, t + 52u));
    assert(motor_set_target(AXIS_HT, 0.2f, t + 52u));
    busy = true;
    motor_tick(t + 62u);
    assert(!motor_armed(AXIS_HT));
    busy = false;
    motor_tick(t + 63u);
    assert(last.data[0] == 1 && !motor_arm(AXIS_HT, t + 63u));
}

int main(void)
{
    test_boot_and_dji();
    test_dm();
    test_ht();
    return 0;
}
