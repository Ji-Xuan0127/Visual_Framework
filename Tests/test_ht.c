#include "dvc_motor_ht.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define HALF_TURN_RAD 3.14159265359f

/* 校验全部八个字节，短帧尾部必须清零，避免复用上一条指令的数据。 */
static void check_frame(const can_frame_t *frame, uint32_t id, bool extended,
                        uint8_t len, const uint8_t data[8])
{
    assert(frame->id == id && frame->extended == extended && frame->len == len);
    assert(memcmp(frame->data, data, 8) == 0);
}

static void test_s2(void)
{
    const ht_config_t cfg = {.model = HT_4530, .protocol = HT_S2, .id = 1};
    can_frame_t f;
    ht_command_t cmd = {.mode = HT_POSITION_LIMIT, .position_rad = HALF_TURN_RAD,
                        .velocity_rad_s = HALF_TURN_RAD, .torque_nm = 1.24f};
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 0x18001, true, 8, (uint8_t[]){0x1f, 0x0e, 0x88, 0x13, 0xd0, 7, 124, 0});
    cmd.mode = HT_POSITION;
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 0x18001, true, 4, (uint8_t[8]){0x1d, 0x0e, 0x88, 0x13});
    cmd.mode = HT_VELOCITY;
    cmd.velocity_rad_s = -HALF_TURN_RAD;
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 0x18001, true, 4, (uint8_t[8]){0x1c, 0x0e, 0x30, 0xf8});
    cmd.mode = HT_TORQUE;
    cmd.torque_nm = -2.0f;
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 0x18001, true, 4, (uint8_t[8]){0x1b, 0x0e, 0x38, 0xff});
    cmd.mode = HT_BRAKE;
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 0x18001, true, 2, (uint8_t[8]){0x18, 0x0e});
    assert(ht_stop(&cfg, &f));
    check_frame(&f, 0x18001, true, 2, (uint8_t[8]){1, 0x0e});
    assert(ht_query(&cfg, &f));
    check_frame(&f, 0x18001, true, 2, (uint8_t[8]){0, 0x0e});

    f = (can_frame_t){.id = 0x10100, .extended = true, .len = 8,
                      .data = {0x0e, 3, 0x78, 0xec, 0xd0, 7, 0x38, 0xff}};
    ht_feedback_t fb;
    assert(ht_decode(&cfg, &f, &fb));
    assert(fabsf(fb.position_rad + HALF_TURN_RAD) < 1e-5f);
    assert(fabsf(fb.velocity_rad_s - HALF_TURN_RAD) < 1e-5f);
    assert(fabsf(fb.torque_nm + 2.0f) < 1e-5f);
    assert(fb.has_fault_code && fb.fault == 3);
    f.extended = false;
    assert(!ht_decode(&cfg, &f, &fb));
    f.extended = true;
    f.data[0] = 0x27;
    assert(!ht_decode(&cfg, &f, &fb));
    f.data[0] = 0x0e;
    f.len = 7;
    assert(!ht_decode(&cfg, &f, &fb));
    f.len = 8;
    f.id = 0x10200;
    assert(!ht_decode(&cfg, &f, &fb));
    assert(fb.fault == 3);
}

static void test_sdk(void)
{
    ht_config_t cfg = {.model = HT_4530, .protocol = HT_SDK_217, .id = 1};
    can_frame_t f;
    ht_command_t cmd = {.mode = HT_POSITION_LIMIT, .position_rad = -HALF_TURN_RAD,
                        .velocity_rad_s = HALF_TURN_RAD, .torque_nm = 1.24f};
    assert(ht_query(&cfg, &f));
    check_frame(&f, 0x8001, true, 2, (uint8_t[8]){0x17, 1});
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 1, false, 8, (uint8_t[8]){7, 0x35, 0xd0, 7, 200, 0, 0x78, 0xec});
    cmd.mode = HT_POSITION;
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 1, false, 8, (uint8_t[8]){7, 7, 0x78, 0xec, 0, 0, 0, 0x80});
    cmd.mode = HT_VELOCITY;
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 1, false, 8, (uint8_t[8]){7, 7, 0, 0x80, 0xd0, 7, 0, 0x80});
    cmd.mode = HT_BRAKE;
    assert(ht_encode(&cfg, &cmd, &f));
    check_frame(&f, 1, false, 3, (uint8_t[8]){1, 0, 0x0f});
    assert(ht_stop(&cfg, &f));
    check_frame(&f, 1, false, 3, (uint8_t[8]){1, 0, 0});

    /* 同一原始值 100 在四种铭牌和固件组合下对应四种力矩。 */
    const ht_model_t models[] = {HT_4530, HT_4530, HT_5036, HT_5036};
    const float k[] = {0.62f, 0.64f, 0.67f, 0.70f};
    ht_feedback_t fb;
    for (unsigned i = 0; i < 4; ++i) {
        cfg.model = models[i];
        cfg.protocol = (i % 2) ? HT_SDK_217_8353 : HT_SDK_217;
        cmd.mode = HT_TORQUE;
        cmd.torque_nm = -k[i];
        assert(ht_encode(&cfg, &cmd, &f));
        check_frame(&f, 1, false, 4, (uint8_t[8]){5, 0x13, 0x9c, 0xff});
        f = (can_frame_t){.id = 0x100, .len = 8, .data = {0x27, 1, 0, 0, 0, 0, 100, 0}};
        assert(ht_decode(&cfg, &f, &fb));
        assert(!fb.has_fault_code && fabsf(fb.torque_nm - k[i]) < 1e-5f);
    }
    f.data[1] = 2;
    assert(!ht_decode(&cfg, &f, &fb));
    f.data[0] = 0x01;
    assert(ht_decode(&cfg, &f, &fb));
    assert(fb.has_fault_code && fb.fault == 2);
    cfg.id = 126;
    f.id = 0x7e00;
    assert(!ht_decode(&cfg, &f, &fb));
    f.extended = true;
    assert(ht_decode(&cfg, &f, &fb));
}

static void test_rejections(void)
{
    ht_config_t cfg = {.model = HT_4530, .protocol = HT_S2, .id = 1};
    can_frame_t f = {.id = 123};
    ht_command_t cmd = {.mode = HT_TORQUE, .torque_nm = 2.1f};
    assert(!ht_encode(&cfg, &cmd, &f));
    cmd.torque_nm = NAN;
    assert(!ht_encode(&cfg, &cmd, &f));
    cmd.mode = HT_POSITION;
    cmd.position_rad = 21.0f;
    assert(!ht_encode(&cfg, &cmd, &f));
    cmd.position_rad = INFINITY;
    assert(!ht_encode(&cfg, &cmd, &f));
    cmd.position_rad = 0;
    cmd.mode = HT_POSITION_LIMIT;
    cmd.velocity_rad_s = 0.0001f;
    cmd.torque_nm = 1;
    assert(!ht_encode(&cfg, &cmd, &f));
    cmd.velocity_rad_s = 1;
    cmd.torque_nm = -1;
    assert(!ht_encode(&cfg, &cmd, &f));
    cmd.mode = HT_VELOCITY;
    cmd.velocity_rad_s = 5;
    assert(!ht_encode(&cfg, &cmd, &f));
    assert(f.id == 123);
    cfg.model = HT_5036;
    assert(ht_encode(&cfg, &cmd, &f));
    cmd.mode = (ht_mode_t)0;
    assert(!ht_encode(&cfg, &cmd, &f));
    assert(!ht_encode(&cfg, NULL, &f));
    assert(!ht_stop(&cfg, NULL));
    assert(!ht_query(NULL, &f));
    cfg.id = 0;
    assert(!ht_config_valid(&cfg));
    cfg.id = 127;
    assert(!ht_config_valid(&cfg));
    cfg.id = 1;
    cfg.protocol = (ht_protocol_t)0;
    assert(!ht_config_valid(&cfg));
    cfg.protocol = HT_S2;
    cfg.model = (ht_model_t)0;
    assert(!ht_config_valid(&cfg));
}

int main(void)
{
    test_s2();
    test_sdk();
    test_rejections();
    puts("HT motor tests passed");
    return 0;
}
