/* dm02_test_pure / alg_basic · C11 */
#include "alg_basic.h"
#include <float.h>
#include <string.h>

uint16_t alg_reverse16(const void *src, void *dst)
{
    if (!src) return 0;
    const uint8_t *p = src;
    const uint8_t reversed[] = {p[1], p[0]};
    if (dst) memcpy(dst, reversed, sizeof reversed);
    return (uint16_t)((uint16_t)reversed[1] << 8 | reversed[0]);
}

uint32_t alg_reverse32(const void *src, void *dst)
{
    if (!src) return 0;
    const uint8_t *p = src;
    const uint8_t reversed[] = {p[3], p[2], p[1], p[0]};
    if (dst) memcpy(dst, reversed, sizeof reversed);
    return (uint32_t)reversed[3] << 24 | (uint32_t)reversed[2] << 16 |
           (uint32_t)reversed[1] << 8 | reversed[0];
}

uint8_t alg_sum8(const uint8_t *data, size_t len)
{
    uint8_t sum = 0;
    if (data) while (len--) sum += *data++;
    return sum;
}

uint16_t alg_sum16(const uint16_t *data, size_t len)
{
    uint16_t sum = 0;
    if (data) while (len--) sum += *data++;
    return sum;
}

uint32_t alg_sum32(const uint32_t *data, size_t len)
{
    uint32_t sum = 0;
    if (data) while (len--) sum += *data++;
    return sum;
}

float alg_sinc(float x)
{
    return fabsf(x) <= 2.0f * FLT_EPSILON ? 1.0f : sinf(x) / x;
}

float alg_wrap(float x, float period)
{
    if (!(period > 0.0f) || !isfinite(period) || !isfinite(x)) return NAN;
    float r = fmodf(x, period);
    if (r >= period * 0.5f) r -= period;
    else if (r < -period * 0.5f) r += period;
    return r;
}

bool alg_float_to_int(float v, float lo, float hi, int32_t a, int32_t b, int32_t *out)
{
    if (!out || !isfinite(v) || !isfinite(lo) || !isfinite(hi) || lo == hi) return false;
    double mapped = (double)a + ((double)v - lo) / ((double)hi - lo) * ((double)b - a);
    if (mapped < INT32_MIN || mapped > INT32_MAX) return false;
    *out = (int32_t)mapped;
    return true;
}

float alg_int_to_float(int32_t v, int32_t lo, int32_t hi, float a, float b)
{
    if (lo == hi) return NAN;
    return (float)(a + ((double)v - lo) / ((double)hi - lo) * ((double)b - a));
}
