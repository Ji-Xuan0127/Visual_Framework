#ifndef DM02_ALG_FILTER_KALMAN_H
#define DM02_ALG_FILTER_KALMAN_H
#include "alg_matrix.h"

/* x 为状态列向量，p 为协方差，k 为最近一次更新的增益。允许仅预测。 */
typedef struct {
    alg_matrix_t x, p, k;
    float chi2_limit, innovation_chi2; /* 门限为 0 时不剔除异常测量。 */
    bool measurement_used;
} alg_kalman_t;
bool alg_kalman_init(alg_kalman_t *filter, const alg_matrix_t *x, const alg_matrix_t *p);
bool alg_kalman_predict(alg_kalman_t *filter, const alg_matrix_t *a,
                        const alg_matrix_t *b, const alg_matrix_t *u, const alg_matrix_t *q);
bool alg_kalman_update(alg_kalman_t *filter, const alg_matrix_t *h,
                       const alg_matrix_t *z, const alg_matrix_t *r);

/* KF 与 EKF 共用的协方差传播和 Joseph 形式更新。 */
bool alg_covariance(alg_matrix_t *out, const alg_matrix_t *jacobian, const alg_matrix_t *p);
bool alg_kalman_propagate(alg_kalman_t *filter, const alg_matrix_t *next,
                          const alg_matrix_t *fx, const alg_matrix_t *noise);
bool alg_kalman_correct(alg_kalman_t *filter, const alg_matrix_t *expected,
                        const alg_matrix_t *hx, const alg_matrix_t *z, const alg_matrix_t *noise);
#endif
