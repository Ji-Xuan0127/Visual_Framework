/* dm02_test_pure / bsp_bmi088_fusion · C11 */
#include "bsp_bmi088_fusion.h"
#include "alg_basic.h"
#include "bsp_bmi088_accel.h"
#include <string.h>

/* yssickjgd / dm02_test_pure 4 状态、3 输入、3 测量四元数 EKF。 */
static const alg_matrix_t q_noise = {3, 3, {0.865f,0,0, 0,0.975f,0, 0,0,1.077f}};
static const alg_matrix_t r_noise = {3, 3, {0.446f,0,0, 0,0.476f,0, 0,0,0.537f}};

static bool predict_model(const alg_matrix_t *x, const alg_matrix_t *u, float dt,
                          alg_matrix_t *value, alg_matrix_t *fx, alg_matrix_t *fw)
{
    const float *v = x->data;
    const float t = 0.5f*dt;
    float a = t*u->data[0], b = t*u->data[1], c = t*u->data[2];
    *fx = ALG_MATRIX(4, 4, 1,-a,-b,-c, a,1,c,-b, b,-c,1,a, c,b,-a,1);
    *fw = ALG_MATRIX(4, 3, -v[1],-v[2],-v[3], v[0],-v[3],v[2],
                            v[3],v[0],-v[1], -v[2],v[1],v[0]);
    return alg_mat_affine(fw, fw, t, 0) && alg_mat_mul(value, fx, x) &&
           alg_mat_normalize(value, value);
}

static bool gravity_model(const alg_matrix_t *state, const alg_matrix_t *u, float dt,
                          alg_matrix_t *gravity, alg_matrix_t *hx, alg_matrix_t *hv)
{
    (void)u;
    (void)dt;
    float w = state->data[0], x = state->data[1], y = state->data[2], z = state->data[3];
    *gravity = ALG_MATRIX(3, 1, 2*(x*z-w*y), 2*(y*z+w*x), w*w-x*x-y*y+z*z);
    *hx = ALG_MATRIX(3, 4, -2*y,2*z,-2*w,2*x, 2*x,2*w,2*z,2*y, 2*w,-2*x,-2*y,2*z);
    return alg_mat_eye(hv, 3, 3);
}

static void rotate(float dst[3], const float matrix[9], const float src[3])
{
    for (size_t i = 0; i < 3; ++i) {
        const float *r = matrix + i*3;
        dst[i] = r[0]*src[0] + r[1]*src[1] + r[2]*src[2];
    }
}

bool bmi088_fusion_init(bmi088_fusion_t *f, const bmi088_calibration_t *cal)
{
    if (!f) return false;
    bmi088_calibration_t c = { .accel_matrix = {1,0,0, 0,1,0, 0,0,1} };
    if (cal) {
        alg_matrix_t m = ALG_MATRIX(3, 3, 0);
        memcpy(m.data, cal->accel_matrix, sizeof cal->accel_matrix);
        if (!alg_mat_inverse(&m, &m)) return false;
        for (size_t i = 0; i < 3; ++i)
            if (!isfinite(cal->gyro_offset_rad_s[i]) || !isfinite(cal->accel_offset_mps2[i])) return false;
        c = *cal;
    }
    *f = (bmi088_fusion_t){ .calibration = c };
    return true;
}

static bool align_gravity(alg_kalman_t *ekf, float yaw, const float *a)
{
    alg_quat_t q = alg_quat_from_euler(yaw, asinf(alg_clamp(-a[0], -1, 1)), atan2f(a[1], a[2]));
    alg_matrix_t x = ALG_MATRIX(4, 1, q.w,q.x,q.y,q.z);
    if (!alg_kalman_init(ekf, &x, NULL)) return false;
    ekf->chi2_limit = 5.0f;
    ekf->measurement_used = true;
    return true;
}

static bool estimate(alg_kalman_t *ekf, const alg_matrix_t *gyro, const alg_matrix_t *accel,
                     uint64_t start, uint64_t end, uint64_t measurement)
{
    const float dt = (float)(end - start) * 1e-6f;
    ekf->measurement_used = false;
    if (measurement <= start || measurement > end)
        return alg_ekf_predict(ekf, predict_model, gyro, &q_noise, dt);

    /* 两路 DRDY 不同步，把角速率积分分到加速度计采样点两侧。 */
    float before = (float)(measurement - start) * 1e-6f;
    if (!alg_ekf_predict(ekf, predict_model, gyro, &q_noise, before) ||
        !alg_ekf_update(ekf, gravity_model, accel, &r_noise, before) ||
        !alg_mat_normalize(&ekf->x, &ekf->x)) return false;
    return end == measurement || alg_ekf_predict(ekf, predict_model, gyro, &q_noise,
                                                  (float)(end - measurement) * 1e-6f);
}

static bool output(bmi088_attitude_t *out, const alg_kalman_t *ekf, const float *accel, const float *gyro)
{
    const float *x = ekf->x.data;
    alg_quat_t q = { x[0], x[1], x[2], x[3] };
    alg_matrix_t rotation;
    if (!alg_quat_rotation(&rotation, q) || !alg_quat_euler(out->ypr_rad, q) ||
        !alg_quat_axis(out->axis, &out->angle_rad, q)) return false;
    out->quaternion = q;
    memcpy(out->rotation, rotation.data, sizeof out->rotation);
    for (size_t i = 0; i < 3; ++i) {
        out->accel_body_mps2[i] = accel[i] - rotation.data[6+i] * BMI088_GRAVITY_MPS2;
        out->gyro_body_rad_s[i] = gyro[i];
    }
    rotate(out->accel_odom_mps2, out->rotation, out->accel_body_mps2);
    rotate(out->gyro_odom_rad_s, out->rotation, out->gyro_body_rad_s);
    out->accel_used = ekf->measurement_used;
    out->accel_chi2 = ekf->innovation_chi2;
    return true;
}

bool bmi088_fusion_update(bmi088_fusion_t *f, const bmi088_sample_t *s,
                          uint64_t gyro_us, uint64_t accel_us)
{
    if (!f || !s || (f->initialized && gyro_us <= f->gyro_us)) return false;
    alg_matrix_t gyro = ALG_MATRIX(3, 1, 0), accel = ALG_MATRIX(3, 1, 0), unit;
    rotate(accel.data, f->calibration.accel_matrix, s->accel_mps2);
    for (size_t i = 0; i < 3; ++i) {
        accel.data[i] += f->calibration.accel_offset_mps2[i];
        gyro.data[i] = s->gyro_rad_s[i] + f->calibration.gyro_offset_rad_s[i];
    }
    if (!alg_mat_valid(&gyro) || !alg_mat_valid(&accel)) return false;
    alg_kalman_t ekf = f->ekf;
    bool gravity = alg_mat_normalize(&unit, &accel);
    bool fresh = gravity && accel_us <= gyro_us && gyro_us - accel_us <= 100000u;
    if (!f->initialized || gyro_us - f->gyro_us > 100000u) {
        if (!fresh || !align_gravity(&ekf, f->attitude.ypr_rad[0], unit.data)) return false;
    } else {
        uint64_t measurement = fresh && accel_us > f->accel_us ? accel_us : 0;
        if (!estimate(&ekf, &gyro, &unit, f->gyro_us, gyro_us, measurement)) return false;
    }
    bmi088_attitude_t result;
    if (!output(&result, &ekf, accel.data, gyro.data)) return false;
    f->ekf = ekf;
    f->attitude = result;
    f->initialized = true;
    f->gyro_us = gyro_us;
    if (fresh && accel_us >= f->accel_us) f->accel_us = accel_us;
    return true;
}
