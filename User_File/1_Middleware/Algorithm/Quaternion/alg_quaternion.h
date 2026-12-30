#ifndef DM02_ALG_QUATERNION_H
#define DM02_ALG_QUATERNION_H
#include "alg_matrix.h"

typedef struct { float w, x, y, z; } alg_quat_t;
#define ALG_QUAT_IDENTITY ((alg_quat_t){1, 0, 0, 0})

alg_quat_t alg_quat_conj(alg_quat_t q);
alg_quat_t alg_quat_scale(alg_quat_t q, float scale);
alg_quat_t alg_quat_mul(alg_quat_t a, alg_quat_t b);
bool alg_quat_normalize(alg_quat_t *q);
bool alg_quat_inverse(alg_quat_t *out, alg_quat_t q);
bool alg_quat_div(alg_quat_t *out, alg_quat_t a, alg_quat_t b);
bool alg_quat_left_matrix(alg_matrix_t *out, alg_quat_t q);
bool alg_quat_rotation(alg_matrix_t *out, alg_quat_t q);
bool alg_quat_from_rotation(alg_quat_t *out, const alg_matrix_t *rotation);
/* 与 Pure 一致，欧拉角按 yaw、pitch、roll 排列，ZYX 顺序，单位 rad。 */
alg_quat_t alg_quat_from_euler(float yaw, float pitch, float roll);
bool alg_quat_euler(float ypr[3], alg_quat_t q);
bool alg_quat_from_axis(alg_quat_t *out, const float axis[3], float angle_rad);
bool alg_quat_axis(float axis[3], float *angle_rad, alg_quat_t q);
bool alg_quat_rotate(float out[3], alg_quat_t q, const float v[3]);
#endif
