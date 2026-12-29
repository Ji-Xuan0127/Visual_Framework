#include "dvc_motor_dm.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 用预先写好的总线字节比对，避免编码和解码共有的错位问题被回环测试掩盖。 */
static void expect_frame(const can_frame_t *frame, uint32_t id, uint8_t len,
                         const uint8_t *expected)
{
    assert(!frame->extended && frame->id == id && frame->len == len);
    assert(memcmp(frame->data, expected, len) == 0);
}

static void test_commands(void)
{
    dm_config_t cfg = DM_J4310_CONFIG(0x21, 0x11, DM_MODE_POS_VEL);
    can_frame_t frame = {.extended = true};
    assert(dm_build_query(&cfg, &frame));
    expect_frame(&frame, 0x7FF, 8, (uint8_t[]){0x21, 0, 0xCC, 0, 0, 0, 0, 0});

    const dm_command_t cmds[] = {DM_CMD_CLEAR_ERROR, DM_CMD_ENABLE, DM_CMD_DISABLE, DM_CMD_SAVE_ZERO};
    for (unsigned i = 0; i < 4; ++i) {
        assert(dm_build_command(&cfg, cmds[i], &frame));
        expect_frame(&frame, 0x121, 8,
                     (uint8_t[]){255, 255, 255, 255, 255, 255, 255, (uint8_t)(0xFB + i)});
    }
    assert(!dm_build_command(&cfg, (dm_command_t)0xFA, &frame));
    assert(!dm_build_command(&cfg, (dm_command_t)0xFF, &frame));
    cfg.p_max = NAN;
    assert(!dm_build_command(&cfg, DM_CMD_ENABLE, &frame));
    assert(dm_build_command(&cfg, DM_CMD_DISABLE, &frame));
    cfg.motor_id = 0;
    assert(!dm_build_query(&cfg, &frame));
    cfg.motor_id = 0x100;
    assert(!dm_build_query(&cfg, &frame));
    cfg.motor_id = 1;
    cfg.master_id = 0x800;
    assert(!dm_build_query(&cfg, &frame));
    cfg.master_id = 0;
    cfg.mode = (dm_mode_t)0x400;
    assert(!dm_build_query(&cfg, &frame));
    assert(!dm_build_query(NULL, &frame));
}

static void test_mit(void)
{
    dm_config_t cfg = DM_J4310_CONFIG(1, 0, DM_MODE_MIT);
    can_frame_t frame = {.extended = true};
    assert(dm_build_mit(&cfg, 0, 0, 0, 0, 0, &frame));
    expect_frame(&frame, 1, 8, (uint8_t[]){0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 0x07, 0xFF});
    /* 原驱动的零点和半量程，防止切换公式时产生一个刻度的偏差。 */
    assert(dm_build_mit(&cfg, -6.25f, -12.5f, 0, 0, -5, &frame));
    expect_frame(&frame, 1, 8, (uint8_t[]){0x3F, 0xFF, 0x3F, 0xF0, 0, 0, 0x03, 0xFF});
    assert(dm_build_mit(&cfg, -12.5f, -25, 0, 0, -10, &frame));
    expect_frame(&frame, 1, 8, (uint8_t[8]){0});
    assert(dm_build_mit(&cfg, -12.5f, 25, 250, 2.5f, 10, &frame));
    expect_frame(&frame, 1, 8, (uint8_t[]){0, 0, 255, 0xF7, 255, 0x7F, 255, 255});
    assert(!dm_build_mit(&cfg, 12.51f, 0, 0, 0, 0, &frame));
    assert(!dm_build_mit(&cfg, 0, -26, 0, 0, 0, &frame));
    assert(!dm_build_mit(&cfg, 0, 0, 501, 0, 0, &frame));
    assert(!dm_build_mit(&cfg, 0, 0, 0, -1, 0, &frame));
    assert(!dm_build_mit(&cfg, 0, 0, 0, 0, NAN, &frame));
    assert(!dm_build_mit(&cfg, 0, 0, 0, 0, 0, NULL));
    /* 该组合会生成 FF FF FF FF FF FF FF FE，不能误触发置零。 */
    assert(!dm_build_mit(&cfg, 12.5f, 25, 500, 5, 9.999f, &frame));
    expect_frame(&frame, 1, 8, (uint8_t[]){0, 0, 255, 0xF7, 255, 0x7F, 255, 255});
    cfg.v_max = INFINITY;
    assert(!dm_build_mit(&cfg, 0, 0, 0, 0, 0, &frame));
}

static void test_float_modes(void)
{
    dm_config_t cfg = DM_J4310_CONFIG(3, 0, DM_MODE_POS_VEL);
    can_frame_t frame = {.extended = true};
    assert(dm_build_pos_vel(&cfg, -1, 2, &frame));
    expect_frame(&frame, 0x103, 8, (uint8_t[]){0, 0, 0x80, 0xBF, 0, 0, 0, 0x40});
    assert(!dm_build_pos_vel(&cfg, 0, -1, &frame));
    assert(!dm_build_velocity(&cfg, 1, &frame));
    assert(!dm_build_mit(&cfg, 0, 0, 0, 0, 0, &frame));

    cfg.mode = DM_MODE_VELOCITY;
    assert(dm_build_velocity(&cfg, -2, &frame));
    expect_frame(&frame, 0x203, 4, (uint8_t[]){0, 0, 0, 0xC0});
    assert(!dm_build_velocity(&cfg, INFINITY, &frame));

    cfg.mode = DM_MODE_EMIT;
    cfg.i_max = 10;
    assert(dm_build_emit(&cfg, 1, 5, 5, &frame));
    expect_frame(&frame, 0x303, 8, (uint8_t[]){0, 0, 0x80, 0x3F, 0xF4, 1, 0x88, 0x13});
    assert(!dm_build_emit(&cfg, 1, 5, -1, &frame));
    assert(!dm_build_emit(&cfg, 1, 5, 11, &frame));
    cfg.v_max = 1000;
    assert(!dm_build_emit(&cfg, 1, 656, 1, &frame));
    cfg.i_max = 0;
    assert(!dm_build_emit(&cfg, 1, 1, 0, &frame));
    assert(!dm_build_command(&cfg, DM_CMD_ENABLE, &frame));
}

static void test_feedback(void)
{
    dm_config_t cfg = DM_J4310_CONFIG(0x32, 0x514, DM_MODE_MIT);
    dm_feedback_t fb;
    can_frame_t frame = {.id = 0x514, .len = 8, .data = {0x12, 0xFF, 0xFF, 0, 0x0F, 0xFF, 30, 65}};
    assert(dm_decode(&cfg, &frame, &fb));
    assert(fb.status == DM_STATUS_ENABLED && fb.position_rad == 12.5f);
    assert(fb.velocity_rad_s == -25.0f * 2047.0f / 2048.0f && fb.torque_nm == 10);
    assert(fb.mos_temp_c == 30 && fb.rotor_temp_c == 65);
    frame.data[0] = 0xB2;
    frame.data[3] = 0x55;
    frame.data[4] = 0x5A;
    frame.data[5] = 0xAA;
    assert(dm_decode(&cfg, &frame, &fb));
    assert(fb.status == DM_STATUS_MOS_OVERTEMP);
    assert(fb.velocity_rad_s == -682.0f / 2048.0f * 25.0f);
    assert(fb.torque_nm == 683.0f / 2048.0f * 10.0f);
    frame = (can_frame_t){.id = 0x514, .len = 8, .data = {0xB2,0x7F,0xFF,0x7F,0xF7,0xFF}};
    assert(dm_decode(&cfg, &frame, &fb));
    assert(fb.position_rad == 0 && fb.velocity_rad_s == 0 && fb.torque_nm == 0);
    frame.extended = true;
    assert(!dm_decode(&cfg, &frame, &fb));
    frame.extended = false;
    frame.len = 7;
    assert(!dm_decode(&cfg, &frame, &fb));
    frame.len = 8;
    frame.id = 0x515;
    assert(!dm_decode(&cfg, &frame, &fb));
    frame.id = 0x514;
    frame.data[0] = 0x13;
    assert(!dm_decode(&cfg, &frame, &fb));
    assert(fb.status == DM_STATUS_MOS_OVERTEMP);
}

static void test_group(void)
{
    can_frame_t frame = {.extended = true};
    int32_t currents[4] = {16384, -16384, 0x1234, -1};
    assert(dm_group_build(1, currents, &frame));
    expect_frame(&frame, 0x3FE, 8, (uint8_t[]){0, 0x40, 0, 0xC0, 0x34, 0x12, 255, 255});
    assert(dm_group_build(2, currents, &frame) && frame.id == 0x4FE);
    assert(!dm_group_build(0, currents, &frame));
    currents[2] = -16385;
    assert(!dm_group_build(2, currents, &frame));

    dm_group_feedback_t fb;
    frame = (can_frame_t){.id = 0x308, .len = 8, .data = {0x1F, 0xFF, 0xFF, 0x9C, 0x80, 0, 55, 44}};
    assert(dm_group_decode(8, &frame, &fb));
    assert(fb.encoder == 8191 && fb.speed_raw == -100 && fb.current_ma == -32768);
    assert(fb.rotor_temp_c == 55 && fb.mos_temp_c == 44);
    assert(!dm_group_decode(7, &frame, &fb));
    frame.data[0] = 0x20;
    assert(!dm_group_decode(8, &frame, &fb));
}

int main(void)
{
    test_commands();
    test_mit();
    test_float_modes();
    test_feedback();
    test_group();
    puts("DM protocol tests passed");
    return 0;
}
