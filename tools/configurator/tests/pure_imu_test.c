#include "alg_basic.h"
#include "bsp_bmi088_accel.h"
#include "bsp_bmi088_gyro.h"
#include "bsp_bmi088_fusion.h"

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)
#define NEAR(v, ref) (fabsf((v) - (ref)) < 2.e-4f)

int main(void)
{
    static bmi088_fusion_t f;
    bmi088_sample_t s = {0};
    const uint8_t raw[6] = {0,0x40,0,0x80,0,0};
    bmi088_decode_accel(raw, s.accel_mps2);
    bmi088_decode_gyro(raw, s.gyro_rad_s);
    CHECK(NEAR(s.accel_mps2[0], 12*BMI088_GRAVITY_MPS2));
    CHECK(NEAR(s.gyro_rad_s[1], -2000*ALG_DEG_TO_RAD));
    CHECK(!bmi088_decode_temperature((uint8_t[]){0x80,0}, &s.temperature_c));
    CHECK(bmi088_decode_temperature((uint8_t[]){0xff,0xe0}, &s.temperature_c) && NEAR(s.temperature_c,22.875f));

    s = (bmi088_sample_t){0};
    CHECK(bmi088_fusion_init(&f, NULL));
    CHECK(!bmi088_fusion_update(&f, &s, 1000, 1000));
    s.accel_mps2[2] = BMI088_GRAVITY_MPS2;
    CHECK(bmi088_fusion_update(&f, &s, 1000, 1000));
    for (unsigned t = 2000; t <= 21000; t += 1000)
        CHECK(bmi088_fusion_update(&f, &s, t, t - 350));
    CHECK(f.attitude.accel_used && NEAR(f.attitude.quaternion.w, 1));
    CHECK(NEAR(f.attitude.accel_odom_mps2[2], 0));
    s.gyro_rad_s[2] = 1.0f;
    for (unsigned t = 26000; t <= 1021000; t += 5000)
        CHECK(bmi088_fusion_update(&f, &s, t, t));
    CHECK(NEAR(f.attitude.ypr_rad[0], 1) && NEAR(f.attitude.ypr_rad[2], 0));
    CHECK(NEAR(f.attitude.gyro_odom_rad_s[2], 1));
    CHECK(!bmi088_fusion_update(&f, &s, 1021000, 1021000));
    s.accel_mps2[2] *= -1;
    s.gyro_rad_s[2] = 0;
    CHECK(bmi088_fusion_update(&f, &s, 1022000, 1022000));
    CHECK(!f.attitude.accel_used && f.attitude.accel_chi2 > 5);
    CHECK(NEAR(f.attitude.ypr_rad[0], 1));
    s.gyro_rad_s[0] = NAN;
    CHECK(!bmi088_fusion_update(&f, &s, 1023000, 1023000) && f.gyro_us == 1022000);
    s = (bmi088_sample_t){ .accel_mps2 = {0, BMI088_GRAVITY_MPS2, 0} };
    CHECK(bmi088_fusion_update(&f, &s, 1200000, 1200000));
    CHECK(NEAR(f.attitude.ypr_rad[0], 1) && NEAR(f.attitude.ypr_rad[2], ALG_PI/2));
    CHECK(NEAR(f.attitude.accel_body_mps2[1], 0) && NEAR(f.attitude.accel_body_mps2[2], 0));
    CHECK(bmi088_fusion_update(&f, &s, 1201000, 1200000) && !f.attitude.accel_used);

    bmi088_calibration_t cal = {0};
    CHECK(!bmi088_fusion_init(&f, &cal));
    cal.accel_matrix[0] = cal.accel_matrix[4] = cal.accel_matrix[8] = 1;
    cal.gyro_offset_rad_s[0] = -0.1f;
    s.gyro_rad_s[0] = 0.1f;
    CHECK(bmi088_fusion_init(&f, &cal) && bmi088_fusion_update(&f, &s, 1, 1));
    CHECK(NEAR(f.attitude.gyro_body_rad_s[0], 0));
    return 0;
}
