#include "dvc_motor_dji.h"

#include <assert.h>
#include <math.h>
#include <string.h>

static void test_groups(void)
{
    can_frame_t tx = { .extended = true };
    dji_command_t cmd[] = {
        {{DJI_M2006, 3}, -10000}, {{DJI_M3508, 1}, 16384},
        {{DJI_M2006, 4}, 1234}, {{DJI_M3508, 2}, -1}
    };
    assert(dji_group_build(cmd, 4, &tx));
    uint8_t bytes[] = {0x40, 0, 0xFF, 0xFF, 0xD8, 0xF0, 4, 0xD2};
    assert(tx.id == 0x200 && !tx.extended && tx.len == 8 && !memcmp(tx.data, bytes, 8));

    cmd[0].value = -10001;
    assert(!dji_group_build(cmd, 4, &tx) && !memcmp(tx.data, bytes, 8));
    cmd[0] = cmd[1];
    assert(!dji_group_build(cmd, 2, &tx));
    cmd[0].motor.id = 8;
    assert(!dji_group_build(cmd, 2, &tx));
    assert(dji_group_build(cmd, 1, &tx) && tx.id == 0x1FF && tx.data[6] == 0x40);
    cmd[1] = (dji_command_t){{DJI_GM6020_VOLTAGE, 1}, -25000};
    assert(!dji_group_build(cmd, 2, &tx));
    assert(dji_group_build(&cmd[1], 1, &tx) && tx.id == 0x1FF && tx.data[0] == 0x9E);
    cmd[1].motor.id = 7;
    assert(dji_group_build(&cmd[1], 1, &tx) && tx.id == 0x2FF && tx.data[4] == 0x9E);
    cmd[1].motor.model = DJI_GM6020_CURRENT;
    assert(!dji_group_build(&cmd[1], 1, &tx));
    cmd[1].value = 16384;
    assert(dji_group_build(&cmd[1], 1, &tx) && tx.id == 0x2FE);
    cmd[1].motor.id = 1;
    assert(dji_group_build(&cmd[1], 1, &tx) && tx.id == 0x1FE);
    cmd[1].motor.id = 8;
    assert(!dji_group_build(&cmd[1], 1, &tx));
    assert(!dji_group_build(NULL, 1, &tx) && !dji_group_build(cmd, 0, &tx));
}

static void test_decode(void)
{
    dji_config_t cfg = {DJI_M3508, 1};
    dji_feedback_t fb = {0};
    can_frame_t rx = {.id = 0x201, .len = 8, .data = {31,254,255,196,128,0,42,0}};
    assert(isnan(dji_position_rad(&fb, 1)));
    assert(dji_decode(&cfg, &rx, &fb));
    assert(fb.encoder == 8190 && fb.speed_rpm == -60 && fb.current_raw == -32768);
    assert(fb.temperature_c == 42 && fb.travel_ticks == 0);
    assert(fabsf(dji_velocity_rad_s(&fb, 2) + 3.14159265f) < 1e-6f);
    rx.data[0] = 0;
    rx.data[1] = 2;
    assert(dji_decode(&cfg, &rx, &fb) && fb.travel_ticks == 4);
    assert(fabsf(dji_position_rad(&fb, 1) - 0.0030679616f) < 1e-7f);
    rx.data[0] = 31;
    rx.data[1] = 253;
    assert(dji_decode(&cfg, &rx, &fb) && fb.travel_ticks == -1);
    rx.data[0] = 32;
    assert(!dji_decode(&cfg, &rx, &fb) && fb.encoder == 8189);
    rx.data[0] = 1;
    rx.len = 7;
    assert(!dji_decode(&cfg, &rx, &fb));
    rx.len = 8;
    rx.extended = true;
    assert(!dji_decode(&cfg, &rx, &fb));
    rx.extended = false;
    cfg.model = DJI_GM6020_CURRENT;
    assert(!dji_decode(&cfg, &rx, &fb));
    rx.id = 0x205;
    fb.initialized = false;
    assert(dji_decode(&cfg, &rx, &fb) && fb.travel_ticks == 0);
    cfg.model = DJI_M2006;
    cfg.id = 5;
    assert(dji_decode(&cfg, &rx, &fb) && fb.temperature_c == 0);
    assert(isnan(dji_velocity_rad_s(&fb, 0)));
}

int main(void)
{
    test_groups();
    test_decode();
    return 0;
}
