/* dm02_test_pure / alg_filter_ekf · C11 */
#include "alg_filter_ekf.h"
#include <math.h>

bool alg_ekf_predict(alg_kalman_t *filter, alg_ekf_model_t model,
                     const alg_matrix_t *u, const alg_matrix_t *q, float dt_s)
{
    alg_matrix_t next = {0}, fx = {0}, fw = {0};
    return filter && model && isfinite(dt_s) && dt_s > 0 && alg_mat_valid(&filter->x) &&
           alg_mat_valid(u) && u->cols == 1 && model(&filter->x, u, dt_s, &next, &fx, &fw) &&
           alg_covariance(&fw, &fw, q) && alg_kalman_propagate(filter, &next, &fx, &fw);
}

bool alg_ekf_update(alg_kalman_t *filter, alg_ekf_model_t model,
                    const alg_matrix_t *z, const alg_matrix_t *r, float dt_s)
{
    alg_matrix_t expected = {0}, hx = {0}, hv = {0};
    return filter && model && isfinite(dt_s) && dt_s > 0 && alg_mat_valid(&filter->x) &&
           model(&filter->x, NULL, dt_s, &expected, &hx, &hv) &&
           alg_covariance(&hv, &hv, r) && alg_kalman_correct(filter, &expected, &hx, z, &hv);
}
