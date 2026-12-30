#ifndef DM02_BSP_BMI088_FUSION_H
#define DM02_BSP_BMI088_FUSION_H
#include "bsp_bmi088.h"
#include "alg_filter_ekf.h"
#include "alg_quaternion.h"
#include <stdint.h>

/* accel = M * raw + offset。gyro = raw + offset。默认单位阵与零修正量。 */
typedef struct {
    float accel_matrix[9], accel_offset_mps2[3], gyro_offset_rad_s[3];
} bmi088_calibration_t;

typedef struct {
    alg_quat_t quaternion;
    float ypr_rad[3], rotation[9], axis[3], angle_rad;
    float accel_body_mps2[3], accel_odom_mps2[3]; /* 已减去重力 */
    float gyro_body_rad_s[3], gyro_odom_rad_s[3];
    float accel_chi2;
    bool accel_used;
} bmi088_attitude_t;

typedef struct {
    alg_kalman_t ekf;
    bmi088_calibration_t calibration;
    bmi088_attitude_t attitude;
    uint64_t gyro_us, accel_us;
    bool initialized;
} bmi088_fusion_t;

bool bmi088_fusion_init(bmi088_fusion_t *f, const bmi088_calibration_t *calibration);
/* 在前台用递增的陀螺时间戳更新，未到的加速度样本留到下一轮。
 * 超过 100 ms 后由重力重新对准俯仰与横滚。无磁力计，航向只能相对积分。 */
bool bmi088_fusion_update(bmi088_fusion_t *f, const bmi088_sample_t *s,
                          uint64_t gyro_us, uint64_t accel_us);
#endif
