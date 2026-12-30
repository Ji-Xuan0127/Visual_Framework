#ifndef DM02_ALG_MATRIX_H
#define DM02_ALG_MATRIX_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 行优先、零起始下标。无堆分配。8 覆盖 Pure 的 4 维四元数、3 维测量及常用状态。
 * 允许原地计算，维度或数值错误返回 false 且不改动输出。 */
#define ALG_MATRIX_MAX 8
typedef struct {
    uint16_t rows, cols;
    float data[ALG_MATRIX_MAX * ALG_MATRIX_MAX];
} alg_matrix_t;
#define ALG_MATRIX(r, c, ...) ((alg_matrix_t){ (r), (c), { __VA_ARGS__ } })

bool alg_mat_valid(const alg_matrix_t *a);
bool alg_mat_fill(alg_matrix_t *out, size_t rows, size_t cols, float value);
bool alg_mat_eye(alg_matrix_t *out, size_t rows, size_t cols);
bool alg_mat_add(alg_matrix_t *out, const alg_matrix_t *a, const alg_matrix_t *b);
bool alg_mat_sub(alg_matrix_t *out, const alg_matrix_t *a, const alg_matrix_t *b);
bool alg_mat_affine(alg_matrix_t *out, const alg_matrix_t *a, float scale, float offset);
bool alg_mat_mul(alg_matrix_t *out, const alg_matrix_t *a, const alg_matrix_t *b);
bool alg_mat_transpose(alg_matrix_t *out, const alg_matrix_t *a);
bool alg_mat_inverse(alg_matrix_t *out, const alg_matrix_t *a);
bool alg_mat_row(alg_matrix_t *out, const alg_matrix_t *a, size_t row);
bool alg_mat_column(alg_matrix_t *out, const alg_matrix_t *a, size_t col);
float alg_mat_trace(const alg_matrix_t *a);
float alg_mat_norm(const alg_matrix_t *a);
bool alg_mat_normalize(alg_matrix_t *out, const alg_matrix_t *a);
bool alg_mat_equal(const alg_matrix_t *a, const alg_matrix_t *b, float epsilon);
float alg_mat_dot(const alg_matrix_t *a, const alg_matrix_t *b);
float alg_cross2(const float a[2], const float b[2]);
void alg_cross3(float out[3], const float a[3], const float b[3]);
#endif
