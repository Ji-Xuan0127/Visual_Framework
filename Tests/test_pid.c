#include "alg_pid.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

static float step(alg_pid_t *pid, float target, float measured, float dt_s)
{
    float output;
    assert(alg_pid_step(pid, target, measured, dt_s, &output));
    return output;
}

static void test_period_and_reset(void)
{
    alg_pid_t pid = {.kp = 2, .ki = 4, .kd = 0.5f, .integral_limit = 3, .output_limit = 50};
    /* 首次采样无微分，第二次设置值变化但测量不变，第三次测量增加 1。 */
    assert(step(&pid, 4, 3, 0.25f) == 3);
    assert(step(&pid, 5, 3, 0.125f) == 6);
    assert(step(&pid, 5, 4, 0.25f) == 3);
    assert(step(&pid, 5, 4, 0.25f) == 5 && pid.integral == 3);
    alg_pid_reset(&pid);
    assert(pid.integral == 0 && !pid.has_measurement);
    assert(step(&pid, 1, 1, 0.001f) == 0);
    assert(pid.kp == 2 && pid.ki == 4 && pid.kd == 0.5f);
    pid.integral_limit = 0;
    assert(step(&pid, -2, 1, 1) == -6 && pid.integral == 0);
}

static void test_saturation(void)
{
    alg_pid_t pid = {.kp = 2, .ki = 4, .integral_limit = 20, .output_limit = 10};
    /* 长时间饱和不会积累同方向积分，目标回零后输出立即归零。 */
    for (unsigned i = 0; i < 100; ++i) {
        assert(step(&pid, 100, 0, 0.001f) == 10);
    }
    assert(step(&pid, 0, 0, 0.001f) == 0);
    assert(step(&pid, -100, 0, 0.001f) == -10 && pid.integral == 0);

    /* P 项占用 8，积分仅能增加 2。反向误差允许消除已有积分。 */
    assert(step(&pid, 4, 0, 0.25f) == 10 && pid.integral == 2);
    assert(step(&pid, -1, 0, 0.25f) == -1 && pid.integral == 1);
    assert(step(&pid, -4, 0, 0.25f) == -10 && pid.integral == -2);
    assert(step(&pid, 1, 0, 0.25f) == 1 && pid.integral == -1);
    pid.ki = 0;
    assert(step(&pid, 0, 0, 1) == 0);
}

static void test_invalid(void)
{
    alg_pid_t pid = {.kp = 2, .ki = 1, .integral_limit = 1, .output_limit = 20};
    float out = step(&pid, 1, 0, 1);
    assert(!alg_pid_step(&pid, 1, 0, 0, &out));
    assert(out == 0 && !pid.has_measurement && pid.integral == 0);
    assert(!alg_pid_step(&pid, 0, NAN, 1, &out) && out == 0);
    assert(!alg_pid_step(&pid, INFINITY, 0, 1, &out) && out == 0);
    assert(!alg_pid_step(&pid, 1, 0, -1, &out));
    assert(!alg_pid_step(&pid, FLT_MAX, 0, 1, &out) && out == 0);
    assert(!alg_pid_step(&pid, 1, 0, 1, NULL));
    assert(!alg_pid_step(NULL, 1, 0, 1, &out) && out == 0);
    pid.kd = NAN;
    assert(!alg_pid_step(&pid, 1, 0, 1, &out));
    pid.kd = 0;
    pid.output_limit = 0;
    assert(!alg_pid_step(&pid, 1, 0, 1, &out) && out == 0);
}

int main(void)
{
    test_period_and_reset();
    test_saturation();
    test_invalid();
    puts("PID tests passed");
    return 0;
}
