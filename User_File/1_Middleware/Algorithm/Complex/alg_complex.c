/* dm02_test_pure / alg_complex · C11 */
#include "alg_complex.h"
#include <math.h>

alg_complex_t alg_complex_polar(float radius, float angle_rad)
{
    return (alg_complex_t){ radius * cosf(angle_rad), radius * sinf(angle_rad) };
}

float alg_complex_angle(alg_complex_t z)
{
    return atan2f(z.imag, z.real);
}

alg_complex_t alg_complex_conj(alg_complex_t z)
{
    return (alg_complex_t){ z.real, -z.imag };
}

alg_complex_t alg_complex_scale(alg_complex_t z, float scale)
{
    return (alg_complex_t){ z.real * scale, z.imag * scale };
}

alg_complex_t alg_complex_mul(alg_complex_t a, alg_complex_t b)
{
    return (alg_complex_t){ a.real*b.real - a.imag*b.imag, a.real*b.imag + a.imag*b.real };
}

bool alg_complex_inverse(alg_complex_t *out, alg_complex_t z)
{
    float square = z.real*z.real + z.imag*z.imag;
    if (!out || !isfinite(square) || square == 0 || !isfinite(1.0f/square)) return false;
    *out = alg_complex_scale(alg_complex_conj(z), 1.0f/square);
    return true;
}

bool alg_complex_div(alg_complex_t *out, alg_complex_t a, alg_complex_t b)
{
    alg_complex_t inverse;
    if (!out || !alg_complex_inverse(&inverse, b)) return false;
    alg_complex_t result = alg_complex_mul(a, inverse);
    if (!isfinite(result.real) || !isfinite(result.imag)) return false;
    *out = result;
    return true;
}

bool alg_complex_matrix(alg_matrix_t *out, alg_complex_t z, bool rotation_only)
{
    if (!out || !isfinite(z.real) || !isfinite(z.imag)) return false;
    if (rotation_only) {
        float length = hypotf(z.real, z.imag);
        if (!isfinite(length) || length == 0.0f) return false;
        z.real /= length;
        z.imag /= length;
    }
    *out = ALG_MATRIX(2, 2, z.real, -z.imag, z.imag, z.real);
    return true;
}
