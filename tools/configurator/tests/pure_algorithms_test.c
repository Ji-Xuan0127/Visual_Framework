/* 同一组数值断言可用桌面 GCC 或 Cortex-M7 固件执行。失败码为断言行号。 */
#include "alg_basic.h"
#include "alg_complex.h"
#include "alg_filter_frequency.h"
#include "alg_filter_kalman.h"
#include "alg_fsm.h"
#include "alg_pid.h"
#include "alg_quaternion.h"
#include "alg_queue.h"
#include "alg_slope.h"
#include <string.h>

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)
#define NEAR(v, ref) (fabsf((v) - (ref)) < 1.e-4f)

static int basics(void)
{
    uint8_t b[] = { 0, 1, 2, 3, 4 };
    CHECK(alg_reverse32(b + 1, b + 1) == 0x01020304u && b[1] == 4 && b[4] == 1);
    CHECK(alg_reverse16(b + 1, NULL) == 0x0403u && alg_sum8(b, 5) == 10);
    CHECK(alg_sum16((uint16_t[]){65535, 2}, 2) == 1 && alg_sum32((uint32_t[]){UINT32_MAX, 1}, 2) == 0);
    CHECK(alg_invalid_float(NAN) && alg_invalid_float(INFINITY) && !alg_invalid_float(0.0f));
    CHECK(NEAR(alg_sinc(ALG_PI), 0) && alg_sinc(0) == 1);
    CHECK(NEAR(alg_wrap(ALG_PI, ALG_TAU), -ALG_PI));
    CHECK(NEAR(alg_wrap(-ALG_PI - 0.1f, ALG_TAU), ALG_PI - 0.1f));
    CHECK(isnan(alg_wrap(0, 0)));
    int32_t value;
    CHECK(alg_float_to_int(0, -1, 1, 0, 4095, &value) && value == 2047);
    CHECK(!alg_float_to_int(0, 1, 1, 0, 4095, &value));
    CHECK(NEAR(alg_int_to_float(1024, 0, 4096, -2, 2), -1));

    int storage[2], a = 42, z = 43, out;
    alg_queue_t q;
    CHECK(alg_queue_init(&q, storage, sizeof(int), 2) && !alg_queue_pop(&q, &out));
    CHECK(alg_queue_push(&q, &a) && alg_queue_push(&q, &z) && !alg_queue_push(&q, &a));
    CHECK(alg_queue_front(&q, &out) && out == a && alg_queue_pop(&q, &out) && out == a);
    CHECK(alg_queue_push(&q, &a) && alg_queue_rear(&q, &out) && out == a);
    CHECK(alg_queue_pop(&q, &out) && out == z);
    alg_queue_clear(&q);
    CHECK(!q.length && !alg_queue_rear(&q, &out));

    alg_fsm_t fsm;
    CHECK(alg_fsm_init(&fsm, 3, 2));
    alg_fsm_tick(&fsm);
    CHECK(fsm.ticks == 1 && !alg_fsm_set(&fsm, 3) && fsm.current == 2);
    CHECK(alg_fsm_set(&fsm, 1) && fsm.ticks == 0 && fsm.current == 1);
    alg_slope_t slope = { .increase = 2, .decrease = 1, .prefer_real = true };
    CHECK(alg_slope_step(&slope, 5, 1) && slope.out == 3);
    CHECK(alg_slope_step(&slope, 5, 4) && slope.out == 5);
    CHECK(alg_slope_step(&slope, -5, 5) && slope.out == 4);

    float y;
    alg_pure_pid_t pid = {.kp=1, .ki=2, .kf=3, .dead_zone=1, .variable_a=1, .variable_b=5, .separate=6};
    CHECK(alg_pure_pid_step(&pid, 3, 0, 0.1f, &y) && NEAR(y, 11.2f));
    CHECK(alg_pure_pid_step(&pid, 9, 0, 0.1f, &y) && pid.integral == 0);
    CHECK(!alg_pure_pid_step(&pid, 2, 0, 0, &y) && y == 0);
    pid = (alg_pure_pid_t){.kd=2, .output_limit=8, .derivative_on_measurement=true};
    CHECK(alg_pure_pid_step(&pid, 100, 0, 0.1f, &y) && y == 0);
    CHECK(alg_pure_pid_step(&pid, 100, 1, 0.1f, &y) && y == -8);
    return 0;
}

static int matrices(void)
{
    alg_matrix_t a = ALG_MATRIX(2, 3, 1,2,3, 4,5,6);
    alg_matrix_t b = ALG_MATRIX(3, 1, -1,0,1);
    alg_matrix_t t, z, m;
    CHECK(alg_mat_mul(&b, &a, &b) && b.rows == 2 && b.cols == 1 && b.data[0] == 2 && b.data[1] == 2);
    CHECK(alg_mat_transpose(&t, &a) && t.rows == 3 && t.cols == 2 && t.data[1] == 4);
    CHECK(alg_mat_column(&z, &a, 2) && z.data[1] == 6 && !alg_mat_row(&m, &a, 2));
    CHECK(alg_mat_mul(&m, &a, &t) && NEAR(alg_mat_trace(&m), 91));
    CHECK(alg_mat_inverse(&z, &m) && alg_mat_mul(&z, &z, &m) && alg_mat_eye(&t, 2, 2));
    CHECK(alg_mat_equal(&z, &t, 0.0001f));
    a = ALG_MATRIX(2, 2, 0,2, 1,3);
    CHECK(alg_mat_inverse(&z, &a) && NEAR(z.data[0], -1.5f));
    a = ALG_MATRIX(2, 2, 1,2, 2,4);
    CHECK(!alg_mat_inverse(&z, &a) && NEAR(z.data[0], -1.5f));
    CHECK(!alg_mat_eye(&z, 0, 2) && !alg_mat_eye(&z, ALG_MATRIX_MAX+1, 1));
    a.data[1] = NAN;
    CHECK(!alg_mat_add(&z, &a, &a) && !alg_mat_valid(&a));
    float v[] = {1,0,0}, u[] = {0,1,0};
    CHECK(NEAR(alg_cross2(v, u), 1));
    alg_cross3(v, v, u);
    CHECK(NEAR(v[2], 1) && NEAR(v[0], 0));
    alg_complex_t c = alg_complex_polar(2, ALG_PI/2), d;
    CHECK(NEAR(alg_complex_angle(c), ALG_PI/2) && alg_complex_div(&d, c, c) && NEAR(d.real, 1));
    CHECK(!alg_complex_inverse(&d, (alg_complex_t){0}));
    CHECK(alg_complex_matrix(&a, c, true) && NEAR(a.data[2], 1));
    alg_quat_t q, r;
    float axis[3], angle, ypr[3];
    CHECK(alg_quat_from_axis(&q, v, ALG_PI/2) && alg_quat_rotate(u, q, u));
    CHECK(NEAR(u[0], -1) && NEAR(u[1], 0));
    CHECK(alg_quat_axis(axis, &angle, q) && NEAR(axis[2], 1) && NEAR(angle, ALG_PI/2));
    q = alg_quat_from_euler(1.4f, -0.7f, 0.8f);
    CHECK(alg_quat_euler(ypr, q) && NEAR(ypr[0],1.4f) && NEAR(ypr[1],-0.7f) && NEAR(ypr[2],0.8f));
    CHECK(alg_quat_div(&r, q, q) && NEAR(r.w,1));
    for (unsigned i = 0; i < 3; ++i) {
        float unit[3] = {0};
        unit[i] = 1;
        CHECK(alg_quat_from_axis(&q, unit, ALG_PI) && alg_quat_rotation(&a, q));
        CHECK(alg_quat_from_rotation(&r, &a) && alg_quat_rotation(&t, r) && alg_mat_equal(&a, &t, 1e-5f));
    }
    CHECK(!alg_quat_rotation(&a, (alg_quat_t){0}));
    return 0;
}

static int filters(void)
{
    alg_fir_t f;
    float storage[102];
    CHECK(!alg_fir_init(&f, storage, 101, 50, ALG_LOW_PASS, 80, 0, 1000, 0, 0));
    for (int type=ALG_LOW_PASS; type<=ALG_BAND_STOP; ++type) {
        CHECK(alg_fir_init(&f, storage, 102, 50, type, 80, 200, 1000, 0, 0));
        for (int i=0; i<110; ++i) CHECK(alg_fir_step(&f, 2.0f));
        if (type==ALG_LOW_PASS || type==ALG_BAND_STOP) CHECK(NEAR(f.out, 2));
        else CHECK(fabsf(f.out) < 0.2f);
    }
    alg_kalman_t k;
    alg_matrix_t x = ALG_MATRIX(2, 1, 0,1), a = ALG_MATRIX(2, 2, 1,1, 0,1);
    alg_matrix_t b = ALG_MATRIX(2, 1, 0.5f,1), u = ALG_MATRIX(1, 1, 2), q = ALG_MATRIX(2, 2, 0);
    alg_matrix_t h = ALG_MATRIX(1, 2, 1,0), z = ALG_MATRIX(1, 1, 5), r = ALG_MATRIX(1, 1, 1);
    CHECK(alg_kalman_init(&k, &x, NULL) && alg_kalman_predict(&k, &a, &b, &u, &q));
    CHECK(NEAR(k.x.data[0],2) && NEAR(k.x.data[1],3));
    CHECK(alg_kalman_update(&k, &h, &z, &r));
    CHECK(NEAR(k.x.data[0],4) && NEAR(k.x.data[1],4) && NEAR(k.p.data[0],2.0f/3));
    CHECK(NEAR(k.p.data[1], k.p.data[2]));
    h.data[0] = r.data[0] = 0;
    CHECK(!alg_kalman_update(&k, &h, &z, &r) && NEAR(k.x.data[0],4));
    return 0;
}

int main(void)
{
    int rc = basics();
    if (!rc) rc = matrices();
    if (!rc) rc = filters();
    return rc;
}
