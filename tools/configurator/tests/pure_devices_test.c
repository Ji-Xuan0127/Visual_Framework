#include "alg_basic.h"
#include "dvc_dji_control.h"
#include "dvc_dm_group_control.h"
#include "dvc_motor_ht.h"
#include "dvc_powermeter.h"
#include "dvc_serialplot.h"
#include "dvc_vofa.h"
#include <string.h>

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)
#define NEAR(v, ref) (fabsf((v) - (ref)) < 1.e-4f)

static int telemetry(void)
{
    plotter_frame_t f;
    float data[3] = {2, 24, 48};
    CHECK(vofa_encode(&f, VOFA_TAIL, data, 3) && f.length == 16);
    CHECK(!memcmp(f.data, data, 12) && !memcmp(f.data + 12, (uint8_t[]){0,0,128,127}, 4));
    CHECK(!vofa_encode(&f, VOFA_TAIL, data, 25) && f.length == 0);
    CHECK(serialplot_encode(&f, SERIALPLOT_HEADER, true, SERIALPLOT_F32, data, 3));
    CHECK(f.length == 14 && f.data[0] == 0xab && f.data[13] == alg_sum8(f.data+1, 12));
    powermeter_t m = {0};
    CHECK(!powermeter_feed(&m, 55, POWERMETER_HEADER, true, 0));
    for (unsigned i=0; i<14; ++i)
        CHECK(powermeter_feed(&m, f.data[i], POWERMETER_HEADER, true, 10) == (i == 13));
    CHECK(m.current_a == 2 && m.voltage_v == 24 && m.power_w == 48 && powermeter_online(&m, 109));
    f.data[13]++;
    for (unsigned i=0; i<14; ++i) CHECK(!powermeter_feed(&m, f.data[i], POWERMETER_HEADER, true, 100));
    CHECK(!powermeter_online(&m, 110) && m.last_ms == 10 && !m.power_w);
    CHECK(powermeter_can(&m, f.data + 1, 8, UINT32_MAX-10) && m.power_w == 48);
    CHECK(!powermeter_can(&m, f.data + 1, 7, 0) && !powermeter_online(&m, 89));
    CHECK(!serialplot_encode(&f, 0xab, false, (serialplot_type_t)9, data, 3) && !f.length);
    CHECK(serialplot_encode(&f, 0x42, false, SERIALPLOT_I8, data, 3) && f.length == 4);

    plotter_parser_t p = {0};
    const char *names[] = {"P", "D"};
    size_t idx = 0;
    float value = 0;
    unsigned valid = 0;
    const char *commands = "X=5#P=!#D=+0.1.2#D=-2.75#\r\n";
    for (const char *s=commands; *s; ++s) valid += plotter_feed(&p, *s, names, 2, &idx, &value);
    CHECK(valid == 1 && idx == 1 && NEAR(value, -2.75f));
    for (unsigned i=0; i<200; ++i) CHECK(!plotter_feed(&p, 'P', names, 2, &idx, &value));
    CHECK(!plotter_feed(&p, '#', names, 2, &idx, &value) && !p.discard);
    return 0;
}

static int current_loops(void)
{
    dji_control_t c = {.motor={.id=1, .model=DJI_M2006}, .torque_limit_nm=1.0f};
    dji_target_t t = {.mode=DJI_TORQUE, .torque_nm=0.45f, .ff_torque_nm=0.45f};
    can_frame_t frame = {.id=0x201, .len=8, .data={0x1f,0xff,0,60,0x13,0x88}};
    dji_command_t command;
    CHECK(!dji_control_step(&c, &t, 10, 0.001f, &command) && !command.value);
    CHECK(dji_control_update(&c, &frame, 11) && NEAR(c.torque_nm, 0.9f) && !c.power_valid);
    CHECK(NEAR(c.feedback.velocity_rad_s, ALG_TAU/36) && c.position_rad < 0);
    CHECK(dji_control_step(&c, &t, 12, 0.001f, &command) && command.value >= 4999 && command.value <= 5000);
    CHECK(dji_group_build(&command, 1, &frame) && frame.id == 0x200 && frame.data[0] == 0x13);
    CHECK(!dji_control_step(&c, &t, 111, 0.001f, &command) && !command.value);
    c = (dji_control_t){.motor={.id=1, .model=DJI_M3508}, .torque_limit_nm=6.0f,
                        .position_pid.kp=1, .velocity_pid.kp=1};
    frame = (can_frame_t){.id=0x201, .len=8, .data={0,0,0,0,0x20,0}};
    CHECK(dji_control_update(&c, &frame, 20) && NEAR(c.torque_nm, 3) && c.power_valid && c.power_w > 0);
    t = (dji_target_t){.mode=DJI_POSITION, .position_rad=1, .ff_velocity_rad_s=1, .ff_torque_nm=1};
    CHECK(dji_control_step(&c, &t, 21, 0.001f, &command) && command.value >= 8191 && command.value <= 8192);
    c = (dji_control_t){.motor={.id=1, .model=DJI_GM6020_CURRENT}, .torque_limit_nm=3,
                        .nearest_rad=ALG_PI, .position_pid.kp=1, .velocity_pid.kp=1};
    frame.id = 0x205;
    CHECK(dji_control_update(&c, &frame, 20) && NEAR(c.torque_nm, 1.5f*0.741f));
    t = (dji_target_t){.mode=DJI_POSITION, .position_rad=ALG_TAU-0.02f};
    CHECK(dji_control_step(&c, &t, 21, 0.001f, &command) && command.value < 0 && command.value > -200);
    CHECK(dji_group_build(&command, 1, &frame) && frame.id == 0x1fe);
    t.ff_torque_nm = NAN;
    CHECK(!dji_control_step(&c, &t, 22, 0.001f, &command) && !command.value);
    c.motor.model = DJI_GM6020_VOLTAGE;
    CHECK(!dji_control_step(&c, &t, 22, 0.001f, &command));
    return 0;
}

static int other_motors(void)
{
    can_frame_t frame;
    dm_config_t dm = DM_J4310_CONFIG(1, 0, DM_MODE_MIT);
    CHECK(dm_build_mit(&dm, -dm.p_max, -dm.v_max, 0, 0, -dm.t_max, &frame));
    CHECK(!memcmp(frame.data, (uint8_t[8]){0}, 8));
    CHECK(dm_build_command(&dm, DM_CMD_DISABLE, &frame) && frame.data[7] == 0xfd);
    dm_group_control_t ctrl = DM_GROUP_J4310_CONTROL;
    dm_group_feedback_t fb;
    frame = (can_frame_t){.id=0x301, .len=8, .data={0x08,0,0x17,0x70,0x03,0xe8,55,45}};
    CHECK(dm_group_decode(1, &frame, &fb) && dm_group_update(&ctrl, &fb, 10));
    CHECK(NEAR(ctrl.position_rad, ALG_PI/2) && NEAR(ctrl.velocity_rad_s, ALG_TAU) && NEAR(ctrl.torque_nm, 1.2f));
    CHECK(dm_group_build(2, (int32_t[4]){0x1234,-1,0,0}, &frame));
    CHECK(frame.id == 0x4fe && frame.data[0] == 0x34 && frame.data[1] == 0x12);
    ht_config_t ht = {.model=HT_4530, .protocol=HT_S2, .id=1};
    ht_command_t target = {.mode=HT_VELOCITY, .velocity_rad_s=1};
    CHECK(ht_encode(&ht, &target, &frame) && frame.extended);
    CHECK(ht_stop(&ht, &frame) && frame.extended);
    ht.protocol = HT_SDK_217_8353;
    CHECK(ht_encode(&ht, &target, &frame) && !frame.extended);
    return 0;
}

int main(void)
{
    int rc = telemetry();
    if (!rc) rc = current_loops();
    if (!rc) rc = other_motors();
    return rc;
}
