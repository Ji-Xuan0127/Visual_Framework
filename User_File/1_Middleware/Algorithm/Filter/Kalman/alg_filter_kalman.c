/* dm02_test_pure / alg_filter_kalman · C11 */
#include "alg_filter_kalman.h"
#include <math.h>

static bool valid_pair(const alg_matrix_t *x, const alg_matrix_t *p)
{
    if (!alg_mat_valid(x) || x->cols != 1 || !alg_mat_valid(p) ||
        p->rows != x->rows || p->cols != x->rows) return false;
    for (size_t i = 0; i < x->rows; ++i) {
        if (p->data[i*p->cols+i] < 0) return false;
    }
    return true;
}

bool alg_kalman_init(alg_kalman_t *filter, const alg_matrix_t *x, const alg_matrix_t *p)
{
    if (!filter || !alg_mat_valid(x) || x->cols != 1) return false;
    alg_matrix_t identity;
    if (!p) {
        if (!alg_mat_eye(&identity, x->rows, x->rows)) return false;
        p = &identity;
    }
    if (!valid_pair(x, p)) return false;
    *filter = (alg_kalman_t){ .x = *x, .p = *p };
    return true;
}

bool alg_covariance(alg_matrix_t *out, const alg_matrix_t *j, const alg_matrix_t *p)
{
    alg_matrix_t jp, jt;
    return alg_mat_mul(&jp, j, p) && alg_mat_transpose(&jt, j) && alg_mat_mul(out, &jp, &jt);
}

static bool store(alg_kalman_t *filter, const alg_matrix_t *x, alg_matrix_t *p)
{
    if (!valid_pair(x, p) || x->rows != filter->x.rows) return false;
    for (size_t i = 0; i < p->rows; ++i) {
        for (size_t j = 0; j < i; ++j) {
            float *a = &p->data[i*p->cols+j], *b = &p->data[j*p->cols+i];
            *a = *b = 0.5f * *a + 0.5f * *b;
        }
    }
    filter->x = *x;
    filter->p = *p;
    return true;
}

bool alg_kalman_propagate(alg_kalman_t *filter, const alg_matrix_t *next,
                          const alg_matrix_t *fx, const alg_matrix_t *noise)
{
    alg_matrix_t prior;
    return filter && valid_pair(next, noise) && alg_covariance(&prior, fx, &filter->p) &&
           alg_mat_add(&prior, &prior, noise) && store(filter, next, &prior);
}

bool alg_kalman_predict(alg_kalman_t *filter, const alg_matrix_t *a,
                        const alg_matrix_t *b, const alg_matrix_t *u, const alg_matrix_t *q)
{
    alg_matrix_t next, control;
    if (!filter || !alg_mat_mul(&next, a, &filter->x)) return false;
    if ((b || u) && (!alg_mat_mul(&control, b, u) || !alg_mat_add(&next, &next, &control))) return false;
    return alg_kalman_propagate(filter, &next, a, q);
}

bool alg_kalman_correct(alg_kalman_t *filter, const alg_matrix_t *expected,
                        const alg_matrix_t *hx, const alg_matrix_t *z, const alg_matrix_t *noise)
{
    if (!filter || !valid_pair(z, noise) || !isfinite(filter->chi2_limit) || filter->chi2_limit < 0)
        return false;
    alg_matrix_t tmp, gain, innovation, next, p;
    /* K = P H' (H P H' + R)^-1 */
    if (!alg_mat_transpose(&tmp, hx) || !alg_mat_mul(&gain, &filter->p, &tmp) ||
        !alg_mat_mul(&tmp, hx, &gain) || !alg_mat_add(&tmp, &tmp, noise) ||
        !alg_mat_inverse(&tmp, &tmp) || !alg_mat_sub(&innovation, z, expected) ||
        !alg_mat_mul(&next, &tmp, &innovation)) return false;
    const float chi2 = alg_mat_dot(&innovation, &next);
    if (!isfinite(chi2) || chi2 < 0) return false;
    if (filter->chi2_limit > 0 && chi2 > filter->chi2_limit) {
        filter->innovation_chi2 = chi2;
        filter->measurement_used = false;
        return true;
    }
    if (!alg_mat_mul(&gain, &gain, &tmp) || !alg_mat_mul(&tmp, &gain, &innovation) ||
        !alg_mat_add(&next, &filter->x, &tmp)) return false;
    /* P = (I-KH)P(I-KH)' + KRK'。所有中间结果成功后才提交。 */
    if (!alg_mat_eye(&p, next.rows, next.rows) || !alg_mat_mul(&tmp, &gain, hx) ||
        !alg_mat_sub(&tmp, &p, &tmp) || !alg_covariance(&p, &tmp, &filter->p) ||
        !alg_covariance(&tmp, &gain, noise) || !alg_mat_add(&p, &p, &tmp) ||
        !store(filter, &next, &p)) return false;
    filter->k = gain;
    filter->innovation_chi2 = chi2;
    filter->measurement_used = true;
    return true;
}

bool alg_kalman_update(alg_kalman_t *filter, const alg_matrix_t *h,
                       const alg_matrix_t *z, const alg_matrix_t *r)
{
    alg_matrix_t expected;
    return filter && alg_mat_mul(&expected, h, &filter->x) &&
           alg_kalman_correct(filter, &expected, h, z, r);
}
