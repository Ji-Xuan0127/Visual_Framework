/* 同一底盘同时绑定四种速度模式，验证单位、使能确认及任一轴失败时的联停。 */
#include "tsk_background.h"
#include "tsk_chassis_action.h"
#include "tsk_motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static task_status_t status = {.can_ready=true, .serial_ready=true, .remote_online=true,
                               .heading_online=true};
static can_frame_t sent[4];
static bool reject_dm;

const task_status_t *Task_Status(void) { return &status; }

bool can_get_stats(can_bus_t bus, can_stats_t *stats)
{
    *stats = (can_stats_t){0};
    return bus < CAN_BUS_COUNT;
}

bool can_send(can_bus_t bus, const can_frame_t *frame)
{
    for (unsigned i=0; i<4; ++i) {
        if (motor_configs[i].bus == bus && motor_configs[i].tx_id == frame->id) {
            if (reject_dm && i == AXIS_WHEEL_2) return false;
            sent[i] = *frame;
            return true;
        }
    }
    assert(0);
    return false;
}

static void feedback(motor_axis_t axis, uint32_t now, uint8_t head)
{
    const motor_config_t *m = &motor_configs[axis];
    can_rx_t rx = {.received_ms=now, .frame={.id=m->rx_id, .len=8,
                                           .extended=m->rx_id>0x7ff, .data={head}}};
    motor_on_rx(m->bus, &rx);
}

static void tick(uint32_t now, bool enable)
{
    status.controller.enabled = enable;
    status.controller.released = !enable;
    status.controller.neutral = status.controller.heading_rad == 0.0f;
    chassis_tick(now);
    motor_tick(now);
    chassis_check_motors();
}

static void stopped(void)
{
    assert(!chassis_status()->armed);
    for (unsigned i=0; i<4; ++i) assert(!motor_armed(i));
}

int main(void)
{
    feedback(AXIS_WHEEL_1, 1, 0);
    feedback(AXIS_WHEEL_2, 1, 2);
    feedback(AXIS_WHEEL_3, 1, 0);
    feedback(AXIS_WHEEL_4, 1, 0x0e);
    tick(1, false);
    reject_dm = true;
    tick(2, true);
    stopped(); /* 已授权第一轴，第二轴使能失败，必须撤销第一轴 */
    reject_dm = false;
    tick(3, false);
    tick(4, false);
    tick(5, true);
    assert(chassis_status()->armed && !chassis_status()->running);
    assert(sent[1].data[7] == 0xfc && sent[2].len == 0 && sent[3].len == 0);
    feedback(AXIS_WHEEL_2, 6, 0x12);
    tick(6, true);
    assert(chassis_status()->running);
    status.controller.heading_rad = -1.0f;
    tick(7, true);
    for (unsigned i=0; i<4; ++i) assert(fabsf(chassis_status()->wheel_rad_s[i]-2.0f)<1e-5f);
    assert(sent[0].id == 0x200 && sent[0].data[0] == 0 && sent[0].data[1] == 200);
    float velocity;
    memcpy(&velocity, sent[1].data, sizeof velocity);
    assert(sent[1].len == 4 && fabsf(velocity-2.0f) < 1e-5f);
    assert(sent[2].id == 0x3fe && (sent[2].data[0] || sent[2].data[1]));
    assert(sent[3].data[0] == 0x1c && (sent[3].data[2] | sent[3].data[3]<<8) == 1273);

    reject_dm = true;
    tick(8, true);
    stopped();
    reject_dm = false;
    status.controller.heading_rad = 0;
    tick(9, true);
    tick(10, true);
    tick(11, true);
    stopped();
    feedback(AXIS_WHEEL_2, 12, 2);
    tick(12, false);
    tick(13, true);
    assert(chassis_status()->armed && !chassis_status()->running);
    for (unsigned i=14; i<=33; ++i) tick(i, true);
    stopped();
    assert(sent[1].data[7] == 0xfd); /* 使能确认超时，发送失能 */
    for (unsigned i=34; i<=36; ++i) tick(i, false); /* 等待三帧停机指令发完 */
    tick(37, true);
    assert(chassis_status()->armed && !chassis_status()->running);
    status.controller.heading_rad = 0.5f;
    feedback(AXIS_WHEEL_2, 38, 0x12);
    tick(38, true);
    stopped(); /* 等待达妙确认时右 Y 离开中位，整车撤销使能 */
    puts("mixed chassis: four rad/s drivers, DM enable, partial arm and TX failure OK");
    return 0;
}
