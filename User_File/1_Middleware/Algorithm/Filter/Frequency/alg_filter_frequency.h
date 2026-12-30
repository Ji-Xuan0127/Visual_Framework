#ifndef DM02_ALG_FILTER_FREQUENCY_H
#define DM02_ALG_FILTER_FREQUENCY_H
#include <stdbool.h>
#include <stddef.h>

#define ALG_FIR_DEFAULT_SAMPLE_HZ 1000.0f
#define ALG_FIR_DEFAULT_ORDER 50u
typedef enum { ALG_LOW_PASS, ALG_HIGH_PASS, ALG_BAND_PASS, ALG_BAND_STOP } alg_filter_type_t;
typedef struct {
    float *taps, *samples;
    size_t count, next;
    float low_limit, high_limit, out;
} alg_fir_t;

/* order 为正偶数，工作区由调用者提供，至少包含 2*(order+1) 个 float。
 * 低通使用 low_hz，高通使用 high_hz。上下限均为零时不限制输入。 */
bool alg_fir_init(alg_fir_t *f, float *storage, size_t floats, size_t order,
                  alg_filter_type_t type, float low_hz, float high_hz, float sample_hz,
                  float low_limit, float high_limit);
bool alg_fir_step(alg_fir_t *f, float input);
#endif
