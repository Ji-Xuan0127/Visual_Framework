#ifndef DM02_ALG_FILTER_EKF_H
#define DM02_ALG_FILTER_EKF_H
#include "alg_filter_kalman.h"

/* 一个回调同时计算非线性函数和两个雅可比矩阵，共用三角函数等中间量。
 * 预测传入 u，测量传入 NULL。噪声在输入空间通过 J_noise 传播。 */
typedef bool (*alg_ekf_model_t)(const alg_matrix_t *x, const alg_matrix_t *u, float dt_s,
                                alg_matrix_t *value, alg_matrix_t *j_x, alg_matrix_t *j_noise);
bool alg_ekf_predict(alg_kalman_t *filter, alg_ekf_model_t model,
                     const alg_matrix_t *u, const alg_matrix_t *q, float dt_s);
bool alg_ekf_update(alg_kalman_t *filter, alg_ekf_model_t model,
                    const alg_matrix_t *z, const alg_matrix_t *r, float dt_s);
#endif
