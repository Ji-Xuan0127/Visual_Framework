#ifndef DM02_ALG_BASIC_H
#define DM02_ALG_BASIC_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>

#define ALG_PI 3.14159265358979323846f
#define ALG_TAU (2.0f * ALG_PI)
#define ALG_RPM_TO_RADPS (ALG_TAU / 60.0f)
#define ALG_DEG_TO_RAD (ALG_PI / 180.0f)
#define ALG_CELSIUS_TO_KELVIN 273.15f

static inline void alg_toggle(bool *v) { if (v) *v = !*v; }
static inline float alg_abs(float v) { return fabsf(v); }
static inline float alg_clamp(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}
static inline bool alg_invalid_float(float v) { return v != 0.0f && !isnormal(v); }

/* 大端字节读取。dst 非空时另存反序字节，允许原地反序和不对齐地址。 */
uint16_t alg_reverse16(const void *src, void *dst);
uint32_t alg_reverse32(const void *src, void *dst);
uint8_t alg_sum8(const uint8_t *data, size_t len);
uint16_t alg_sum16(const uint16_t *data, size_t len);
uint32_t alg_sum32(const uint32_t *data, size_t len);
float alg_sinc(float x);
float alg_wrap(float x, float period);  /* [-period/2, period/2) */
bool alg_float_to_int(float v, float lo, float hi, int32_t a, int32_t b, int32_t *out);
float alg_int_to_float(int32_t v, int32_t lo, int32_t hi, float a, float b);
#endif
