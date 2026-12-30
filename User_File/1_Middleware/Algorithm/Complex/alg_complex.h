#ifndef DM02_ALG_COMPLEX_H
#define DM02_ALG_COMPLEX_H
#include "alg_matrix.h"

typedef struct { float real, imag; } alg_complex_t;
alg_complex_t alg_complex_polar(float radius, float angle_rad);
float alg_complex_angle(alg_complex_t z);
alg_complex_t alg_complex_conj(alg_complex_t z);
alg_complex_t alg_complex_scale(alg_complex_t z, float scale);
alg_complex_t alg_complex_mul(alg_complex_t a, alg_complex_t b);
bool alg_complex_inverse(alg_complex_t *out, alg_complex_t z);
bool alg_complex_div(alg_complex_t *out, alg_complex_t a, alg_complex_t b);
/* rotation_only 时只保留旋转，否则返回左乘矩阵。 */
bool alg_complex_matrix(alg_matrix_t *out, alg_complex_t z, bool rotation_only);
#endif
