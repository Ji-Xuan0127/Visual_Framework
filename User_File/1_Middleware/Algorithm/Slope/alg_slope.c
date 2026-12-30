/* dm02_test_pure / alg_slope · C11 */
#include "alg_slope.h"
#include <math.h>

bool alg_slope_step(alg_slope_t *s, float target, float measured)
{
    if (!s || !isfinite(s->increase) || !isfinite(s->decrease) ||
        s->increase < 0.0f || s->decrease < 0.0f || !isfinite(s->out) ||
        !isfinite(target) || (s->prefer_real && !isfinite(measured))) return false;
    float from = s->out;
    if (s->prefer_real && ((target >= measured && measured >= from) ||
                           (target <= measured && measured <= from))) from = measured;
    const float delta = target - from;
    const bool braking = (from > 0.0f && delta < 0.0f) || (from < 0.0f && delta > 0.0f);
    const float step = braking ? s->decrease : s->increase;
    s->out = fabsf(delta) <= step ? target : from + copysignf(step, delta);
    return true;
}
