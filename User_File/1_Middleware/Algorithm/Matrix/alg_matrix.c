/* dm02_test_pure / alg_matrix · C11 */
#include "alg_matrix.h"
#include <float.h>
#include <math.h>
#include <string.h>
#if defined(ARM_MATH_CM7)
#include "arm_math.h"

/* CMSIS-DSP 用可写指针描述输入，只对只读运算使用此视图。 */
static arm_matrix_instance_f32 view(const alg_matrix_t *a)
{
    return (arm_matrix_instance_f32){ a->rows, a->cols, (float *)a->data };
}
#endif

static bool shape(size_t rows, size_t cols)
{
    return rows > 0 && cols > 0 && rows <= ALG_MATRIX_MAX && cols <= ALG_MATRIX_MAX;
}

bool alg_mat_valid(const alg_matrix_t *a)
{
    if (!a || !shape(a->rows, a->cols)) return false;
    for (size_t i = 0; i < (size_t)a->rows * a->cols; ++i) {
        if (!isfinite(a->data[i])) return false;
    }
    return true;
}

static bool commit(alg_matrix_t *out, const alg_matrix_t *m)
{
    if (!out || !alg_mat_valid(m)) return false;
    *out = *m;
    return true;
}

bool alg_mat_fill(alg_matrix_t *out, size_t rows, size_t cols, float value)
{
    if (!out || !shape(rows, cols) || !isfinite(value)) return false;
    *out = ALG_MATRIX(rows, cols, 0);
    for (size_t i = 0; i < rows * cols; ++i) out->data[i] = value;
    return true;
}

bool alg_mat_eye(alg_matrix_t *out, size_t rows, size_t cols)
{
    if (!alg_mat_fill(out, rows, cols, 0.0f)) return false;
    for (size_t i = 0; i < rows && i < cols; ++i) out->data[i * cols + i] = 1.0f;
    return true;
}

static bool same_shape(const alg_matrix_t *a, const alg_matrix_t *b)
{
    return alg_mat_valid(a) && alg_mat_valid(b) && a->rows == b->rows && a->cols == b->cols;
}

static bool combine(alg_matrix_t *out, const alg_matrix_t *a, const alg_matrix_t *b, bool subtract)
{
    if (!same_shape(a, b)) return false;
    alg_matrix_t m = ALG_MATRIX(a->rows, a->cols, 0);
#if defined(ARM_MATH_CM7)
    arm_matrix_instance_f32 x = view(a), y = view(b), z = view(&m);
    arm_status s = subtract ? arm_mat_sub_f32(&x, &y, &z) : arm_mat_add_f32(&x, &y, &z);
    if (s != ARM_MATH_SUCCESS) return false;
#else
    for (size_t i = 0; i < (size_t)m.rows * m.cols; ++i) {
        m.data[i] = subtract ? a->data[i] - b->data[i] : a->data[i] + b->data[i];
    }
#endif
    return commit(out, &m);
}

bool alg_mat_add(alg_matrix_t *out, const alg_matrix_t *a, const alg_matrix_t *b)
{
    return combine(out, a, b, false);
}

bool alg_mat_sub(alg_matrix_t *out, const alg_matrix_t *a, const alg_matrix_t *b)
{
    return combine(out, a, b, true);
}

bool alg_mat_affine(alg_matrix_t *out, const alg_matrix_t *a, float scale, float offset)
{
    if (!alg_mat_valid(a)) return false;
    alg_matrix_t m = ALG_MATRIX(a->rows, a->cols, 0);
    for (size_t i = 0; i < (size_t)m.rows * m.cols; ++i) m.data[i] = a->data[i] * scale + offset;
    return commit(out, &m);
}

bool alg_mat_mul(alg_matrix_t *out, const alg_matrix_t *a, const alg_matrix_t *b)
{
    if (!alg_mat_valid(a) || !alg_mat_valid(b) || a->cols != b->rows) return false;
    alg_matrix_t m = ALG_MATRIX(a->rows, b->cols, 0);
#if defined(ARM_MATH_CM7)
    arm_matrix_instance_f32 x = view(a), y = view(b), z = view(&m);
    if (arm_mat_mult_f32(&x, &y, &z) != ARM_MATH_SUCCESS) return false;
#else
    for (size_t i = 0; i < m.rows; ++i) {
        for (size_t k = 0; k < a->cols; ++k) {
            for (size_t j = 0; j < m.cols; ++j) {
                m.data[i*m.cols+j] += a->data[i*a->cols+k] * b->data[k*b->cols+j];
            }
        }
    }
#endif
    return commit(out, &m);
}

bool alg_mat_transpose(alg_matrix_t *out, const alg_matrix_t *a)
{
    if (!alg_mat_valid(a)) return false;
    alg_matrix_t m = ALG_MATRIX(a->cols, a->rows, 0);
#if defined(ARM_MATH_CM7)
    arm_matrix_instance_f32 x = view(a), z = view(&m);
    if (arm_mat_trans_f32(&x, &z) != ARM_MATH_SUCCESS) return false;
#else
    for (size_t i = 0; i < m.rows; ++i)
        for (size_t j = 0; j < m.cols; ++j) m.data[i*m.cols+j] = a->data[j*a->cols+i];
#endif
    return commit(out, &m);
}

static void swap_rows(alg_matrix_t *a, size_t i, size_t j)
{
    for (size_t k = 0; k < a->cols; ++k) {
        float tmp = a->data[i*a->cols+k];
        a->data[i*a->cols+k] = a->data[j*a->cols+k];
        a->data[j*a->cols+k] = tmp;
    }
}

bool alg_mat_inverse(alg_matrix_t *out, const alg_matrix_t *a)
{
    if (!out || !alg_mat_valid(a) || a->rows != a->cols) return false;
    const size_t n = a->rows;
    alg_matrix_t left = *a, right;
    if (!alg_mat_eye(&right, n, n)) return false;
    float max = 0.0f;
    for (size_t i = 0; i < n*n; ++i) max = fmaxf(max, fabsf(left.data[i]));
    for (size_t i = 0; i < n; ++i) {
        size_t pivot = i;
        for (size_t r = i + 1; r < n; ++r) {
            if (fabsf(left.data[r*n+i]) > fabsf(left.data[pivot*n+i])) pivot = r;
        }
        if (fabsf(left.data[pivot*n+i]) <= max * FLT_EPSILON) return false;
        if (pivot != i) {
            swap_rows(&left, pivot, i);
            swap_rows(&right, pivot, i);
        }
        const float divisor = left.data[i*n+i];
        for (size_t c = 0; c < n; ++c) {
            left.data[i*n+c] /= divisor;
            right.data[i*n+c] /= divisor;
        }
        for (size_t r = 0; r < n; ++r) {
            if (r == i) continue;
            const float factor = left.data[r*n+i];
            for (size_t c = 0; c < n; ++c) {
                left.data[r*n+c] -= factor * left.data[i*n+c];
                right.data[r*n+c] -= factor * right.data[i*n+c];
            }
        }
    }
    return commit(out, &right);
}

bool alg_mat_row(alg_matrix_t *out, const alg_matrix_t *a, size_t row)
{
    if (!out || !alg_mat_valid(a) || row >= a->rows) return false;
    alg_matrix_t m = ALG_MATRIX(1, a->cols, 0);
    memcpy(m.data, a->data + row * a->cols, a->cols * sizeof(float));
    *out = m;
    return true;
}

bool alg_mat_column(alg_matrix_t *out, const alg_matrix_t *a, size_t col)
{
    if (!out || !alg_mat_valid(a) || col >= a->cols) return false;
    alg_matrix_t m = ALG_MATRIX(a->rows, 1, 0);
    for (size_t i = 0; i < a->rows; ++i) m.data[i] = a->data[i*a->cols+col];
    *out = m;
    return true;
}

float alg_mat_trace(const alg_matrix_t *a)
{
    if (!alg_mat_valid(a) || a->rows != a->cols) return NAN;
    float trace = 0;
    for (size_t i = 0; i < a->rows; ++i) trace += a->data[i*(a->cols+1)];
    return trace;
}

float alg_mat_dot(const alg_matrix_t *a, const alg_matrix_t *b)
{
    if (!same_shape(a, b)) return NAN;
    float dot = 0;
    for (size_t i = 0; i < (size_t)a->rows * a->cols; ++i) dot += a->data[i] * b->data[i];
    return dot;
}

float alg_mat_norm(const alg_matrix_t *a)
{
    return sqrtf(alg_mat_dot(a, a));
}

bool alg_mat_normalize(alg_matrix_t *out, const alg_matrix_t *a)
{
    float norm = alg_mat_norm(a);
    return isfinite(norm) && norm > 0 && alg_mat_affine(out, a, 1.0f / norm, 0.0f);
}

bool alg_mat_equal(const alg_matrix_t *a, const alg_matrix_t *b, float epsilon)
{
    if (!same_shape(a, b) || !isfinite(epsilon) || epsilon < 0) return false;
    for (size_t i = 0; i < (size_t)a->rows * a->cols; ++i)
        if (fabsf(a->data[i] - b->data[i]) > epsilon) return false;
    return true;
}

float alg_cross2(const float a[2], const float b[2])
{
    return a && b ? a[0]*b[1] - a[1]*b[0] : NAN;
}

void alg_cross3(float out[3], const float a[3], const float b[3])
{
    if (!out || !a || !b) return;
    const float result[] = { a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0] };
    memcpy(out, result, sizeof result);
}
