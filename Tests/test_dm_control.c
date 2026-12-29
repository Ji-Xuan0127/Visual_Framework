#include "dvc_dm_group_control.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define TAU 6.28318530718f

static void test_feedback(void)
{
    dm_group_control_t motor = DM_GROUP_J4310_CONTROL;
    dm_group_feedback_t fb;
    can_frame_t frame = {.id = 0x301, .len = 8, .data = {0x1F, 0xFE, 0x17, 0x70, 0xFC, 0x18}};
    assert(dm_group_decode(1, &frame, &fb));
    motor.encoder_offset = 2;
    assert(dm_group_update(&motor, &fb, 0));
    assert(motor.total_ticks == 0); /* 首帧 8190 对应零点左侧两个刻度 */
    assert(fabsf(motor.velocity_rad_s - TAU) < 1e-5f);
    assert(fabsf(motor.torque_nm + 1.2f) < 1e-5f);

    /* 完整正转一圈再反转一圈，含两次零点跨越。 */
    const uint16_t ticks[] = {2, 3000, 6000, 8190, 6000, 3000, 2, 8190};
    for (unsigned i = 0; i < 8; ++i) {
        fb.encoder = ticks[i];
        assert(dm_group_update(&motor, &fb, i + 1));
        if (i == 3) {
            assert(motor.total_ticks == 8192 && fabsf(motor.position_rad - TAU) < 1e-5f);
        }
    }
    assert(motor.total_ticks == 0);
    fb.encoder = 8192;
    assert(!dm_group_update(&motor, &fb, 20) && motor.last_rx_ms == 8);
}

static void test_control(void)
{
    /* 仅测试用的参数，满量程 8 N·m，每 N·m 对应 2048 刻度。 */
    dm_group_control_t motor = {
        .gear_ratio = 2, .torque_per_amp = 0.5f, .full_current_a = 8,
        .position_pid = {.kp = 2, .output_limit = 10},
        .velocity_pid = {.kp = 0.5f, .output_limit = 8}
    };
    dm_group_target_t target = {.mode = DM_GROUP_CURRENT, .torque_nm = 2};
    int32_t slots[4] = {100, 0, 0, 0};
    int32_t *raw = &slots[0];
    assert(!dm_group_step(&motor, &target, 0, 0.001f, raw) && *raw == 0);
    assert(dm_group_update(&motor, &(dm_group_feedback_t){0}, 0));
    assert(dm_group_step(&motor, &target, 0, 0.001f, raw) && *raw == 4096);
    can_frame_t frame;
    assert(dm_group_build(1, slots, &frame) && frame.data[0] == 0 && frame.data[1] == 0x10);
    target.torque_nm = -100;
    assert(dm_group_step(&motor, &target, 1, 0.001f, raw) && *raw == -16384);
    target.torque_nm = 100;
    assert(dm_group_step(&motor, &target, 2, 0.001f, raw) && *raw == 16384);

    target = (dm_group_target_t){.mode = DM_GROUP_VELOCITY, .velocity_rad_s = 1,
                                .ff_velocity_rad_s = 2, .ff_torque_nm = 0.5f};
    assert(dm_group_step(&motor, &target, 3, 0.001f, raw) && *raw == 4096);
    target = (dm_group_target_t){.mode = DM_GROUP_POSITION, .position_rad = -1};
    assert(dm_group_step(&motor, &target, 4, 0.001f, raw) && *raw == -2048);
    motor.nearest_rad = TAU / 2;
    target.position_rad = TAU - 0.5f;
    assert(dm_group_step(&motor, &target, 5, 0.001f, raw) && *raw == -1024);
    target.mode = DM_GROUP_STOP;
    assert(!dm_group_step(&motor, &target, 6, 0.001f, raw) && *raw == 0);
    assert(!motor.velocity_pid.has_measurement && !motor.position_pid.has_measurement);
}

static void test_faults(void)
{
    dm_group_control_t motor = DM_GROUP_J4310_CONTROL;
    dm_group_feedback_t fb = {0};
    dm_group_target_t target = {.mode = DM_GROUP_VELOCITY, .velocity_rad_s = 1};
    int32_t raw;
    motor.velocity_pid = (alg_pid_t){.ki = 10, .integral_limit = 2, .output_limit = 4};
    assert(dm_group_update(&motor, &fb, UINT32_MAX - 10));
    assert(dm_group_step(&motor, &target, 88, 0.01f, &raw) && raw > 0);
    assert(!dm_group_step(&motor, &target, 89, 0.01f, &raw) && raw == 0);
    assert(!motor.has_feedback && motor.velocity_pid.integral == 0);
    assert(dm_group_update(&motor, &fb, 100));
    assert(!dm_group_step(&motor, &target, 100, 0, &raw));
    target.velocity_rad_s = NAN;
    assert(!dm_group_step(&motor, &target, 100, 0.001f, &raw) && raw == 0);
    target.mode = DM_GROUP_CURRENT;
    target.torque_nm = INFINITY;
    assert(!dm_group_step(&motor, &target, 100, 0.001f, &raw) && raw == 0);
    motor.gear_ratio = 0;
    assert(!dm_group_update(&motor, &fb, 101));
    assert(!dm_group_step(&motor, &target, 101, 0.001f, &raw) && raw == 0);
}

int main(void)
{
    test_feedback();
    test_control();
    test_faults();
    puts("DM group control tests passed");
    return 0;
}
