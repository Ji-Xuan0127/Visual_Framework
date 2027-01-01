/* 直接运行生成的 C 表和固件逆解。期望值按独立轮距、轴距、轮径手算，
 * 每行对应 1 m/s +X、1 m/s +Y、1 rad/s 正旋转的轮端 rad/s。 */
#include "chassis.h"
#include <assert.h>
#include <math.h>

#define NEAR(a,b) assert(fabsf((a)-(b)) < 0.0001f)
static const float expected[][3] = {
#if TEST_OMNI3
    {10, 0, 2.5f}, {-5, 8.660254f, 2.5f}, {-5, -8.660254f, 2.5f}
#elif TEST_OMNI4
    {8.660254f, 5, 2.5f}, {-8.660254f, 5, 2.5f},
    {-8.660254f, -5, 2.5f}, {8.660254f, -5, 2.5f}
#elif TEST_MECANUM4
    {10, 10, -5.5f}, {-10, 10, 5.5f}, {10, 10, 5.5f}, {-10, 10, -5.5f}
#else
    {10, 0, 2}, {0, 10, 2.5f}, {-20, 20, -4},
#if TEST_CUSTOM4
    {0, -10, 3}  /* -1 电机安装方向只在任务层乘一次 */
#endif
#endif
};

int main(void)
{
    _Static_assert(sizeof expected / sizeof expected[0] == CHASSIS_WHEELS, "wrong wheel count");
    const chassis_speed_t basis[] = {{1,0,0}, {0,1,0}, {0,0,1}};
    float wheels[CHASSIS_WHEELS];
    chassis_config_t cfg = chassis_config;
    for (unsigned j = 0; j < 3; ++j) {
        assert(chassis_solve(&cfg, basis[j], wheels));
        for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) NEAR(wheels[i], expected[i][j]);
    }
    chassis_speed_t v = {0.6f, -0.8f, 1.25f};
    float raw[CHASSIS_WHEELS], peak = 0;
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        raw[i] = expected[i][0]*v.vx_m_s + expected[i][1]*v.vy_m_s + expected[i][2]*v.w_rad_s;
        peak = fmaxf(peak, fabsf(raw[i]));
    }
    cfg.wheel_max_rad_s = peak/2;
    assert(chassis_solve_motion(&cfg, &v, wheels));
    NEAR(v.vx_m_s, 0.3f);
    NEAR(v.vy_m_s, -0.4f);
    NEAR(v.w_rad_s, 0.625f);
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) NEAR(wheels[i], raw[i]/2);

    cfg.wheels[CHASSIS_WHEELS-1].kx = NAN;
    assert(!chassis_solve(&cfg, basis[0], wheels));
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) assert(wheels[i] == 0);
    return 0;
}
