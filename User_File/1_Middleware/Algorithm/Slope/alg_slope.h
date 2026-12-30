#ifndef DM02_ALG_SLOPE_H
#define DM02_ALG_SLOPE_H
#include <stdbool.h>

/* 加减速量为每拍增量。优先实测值时跳过已经走完的区间。 */
typedef struct {
    float increase, decrease, out;
    bool prefer_real;
} alg_slope_t;
bool alg_slope_step(alg_slope_t *slope, float target, float measured);
#endif
