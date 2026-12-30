#ifndef DM02_CHASSIS_H
#define DM02_CHASSIS_H

#include "app_options.h"
#include <stdbool.h>
#include <stdint.h>

#define CHASSIS_WHEELS 4
#define CHASSIS_CONTROL_VERSION 1

#if APP_CHASSIS_DEFAULT
#include "alg_pid.h"

/* 默认四轮底盘每 1 ms 调用一次。速度单位为 rad/s，失败时整组停机。 */
bool chassis_wheel_current(alg_pid_t *pid, float target, float measured, int32_t *raw);
#endif

typedef struct {
    motor_axis_t axis;
    int8_t direction;  /* +1 保留原轮序符号，-1 翻转电机安装方向 */
} chassis_wheel_t;

typedef struct {
    float wheel_distance_mm; /* 轮心到旋转中心，不是两轮间距 */
    float wheel_radius_mm;
    float wheel_max_rad_s, v_max_m_s, w_max_rad_s;
    bool heading;
    float angle_kp, gyro_kp, angle_dead_rad;
    chassis_wheel_t wheels[CHASSIS_WHEELS];
} chassis_config_t;

typedef struct {
    float vx_m_s, vy_m_s, w_rad_s;
} chassis_speed_t;

typedef struct {
    float target_rad, reference_rad_s;
} chassis_heading_t;

extern const chassis_config_t chassis_config;

/* 45° 四轮全向逆解。先限平移模长、角速度，再按峰值等比缩放。
 * 输出为轮端 rad/s，尚未乘安装方向。失败时四轮清零。 */
bool chassis_solve(const chassis_config_t *cfg, chassis_speed_t speed,
                   float wheel_rad_s[CHASSIS_WHEELS]);

/* 同时返回限幅后的底盘速度，便于遥测值与实际轮速目标对应。 */
bool chassis_solve_motion(const chassis_config_t *cfg, chassis_speed_t *speed,
                          float wheel_rad_s[CHASSIS_WHEELS]);

/* 航向与陀螺仪采用 HWT 坐标系，正的底盘旋转使 HWT 航向减小。
 * 按给定的绝对航向走最短角差，输出限幅后的底盘角速度。 */
bool chassis_heading_step(const chassis_config_t *cfg, chassis_heading_t *loop,
                          float target_rad, float yaw_rad, float gyro_z_rad_s, float *w_rad_s);

#endif
