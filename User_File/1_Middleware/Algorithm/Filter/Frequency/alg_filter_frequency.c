/* dm02_test_pure / alg_filter_frequency · C11 */
#include "alg_filter_frequency.h"
#include "alg_basic.h"
#include <float.h>
#include <string.h>

bool alg_fir_init(alg_fir_t *f, float *storage, size_t floats, size_t order,
                  alg_filter_type_t type, float low_hz, float high_hz, float sample_hz,
                  float low_limit, float high_limit)
{
    if (!f || !storage || !order || (order & 1) || floats > SIZE_MAX/sizeof(float) ||
        order >= floats / 2 || !isfinite(sample_hz) || sample_hz <= 0 ||
        !isfinite(low_hz) || !isfinite(high_hz) || low_hz < 0 || high_hz < 0 ||
        !isfinite(low_limit) || !isfinite(high_limit) || low_limit > high_limit) return false;

    const float nyquist = sample_hz * 0.5f;
    float pass_hz = 0;
    switch (type) {
    case ALG_LOW_PASS:
        if (!(low_hz > 0 && low_hz <= nyquist)) return false;
        high_hz = 0;
        break;
    case ALG_HIGH_PASS:
        if (!(high_hz > 0 && high_hz < nyquist)) return false;
        low_hz = 0;
        pass_hz = nyquist;
        break;
    case ALG_BAND_PASS:
    case ALG_BAND_STOP:
        if (!(low_hz > 0 && low_hz < high_hz && high_hz < nyquist)) return false;
        if (type == ALG_BAND_PASS) pass_hz = (low_hz + high_hz) * 0.5f;
        break;
    default: return false;
    }
    float gain = 0.0f;
    for (size_t i = 0; i <= order; ++i) {
        const float t = (float)i - (float)(order / 2);
        float lo = (low_hz / nyquist) * alg_sinc(ALG_PI * (low_hz / nyquist) * t);
        float hi = (high_hz / nyquist) * alg_sinc(ALG_PI * (high_hz / nyquist) * t);
        float impulse = i == order / 2 ? 1.0f : 0.0f;
        float tap = type == ALG_LOW_PASS ? lo : type == ALG_HIGH_PASS ? impulse-hi :
                    type == ALG_BAND_PASS ? hi-lo : impulse+lo-hi;
        storage[i] = tap;
        /* 在通带归一化。高通和带通的直流增益接近零，不能拿来作分母。 */
        gain += tap * cosf(ALG_PI * (pass_hz / nyquist) * t);
    }
    if (!isfinite(gain) || fabsf(gain) <= FLT_EPSILON) return false;
    for (size_t i = 0; i <= order; ++i) storage[i] /= gain;
    *f = (alg_fir_t){ .taps = storage, .samples = storage + order + 1, .count = order + 1,
                      .low_limit = low_limit, .high_limit = high_limit };
    memset(f->samples, 0, f->count * sizeof(float));
    return true;
}

bool alg_fir_step(alg_fir_t *f, float input)
{
    if (!f || !f->count || !isfinite(input)) return false;
    if (f->low_limit != 0 || f->high_limit != 0) input = alg_clamp(input, f->low_limit, f->high_limit);
    f->samples[f->next] = input;
    if (++f->next == f->count) f->next = 0;
    float result = 0.0f;
    for (size_t i = 0, j = f->next; i < f->count; ++i) {
        result += f->taps[i] * f->samples[j];
        if (++j == f->count) j = 0;
    }
    if (!isfinite(result)) return false;
    f->out = result;
    return true;
}
