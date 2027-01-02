#ifndef DM02_DVC_REMOTE_H
#define DM02_DVC_REMOTE_H

#include "dvc_sbus.h"

/* 增量包不能把旧任务中的右 X 旋转、SWB 切档改成右 Y 定角。 */
#define REMOTE_FIXED_Y 1

/* FS-i6X 的十个通道对应 SBUS CH1~16，编号从 1 开始。 */
typedef struct {
    uint8_t right_x, left_y, right_y, left_x, vra, vrb, swa, swb, swc, swd;
    uint16_t left_x_mid, left_y_mid, right_y_mid;
    int8_t left_x_dir, left_y_dir, right_y_dir, swa_dir;
    uint16_t stick_range, dead_zone, switch_mid, timeout_ms;
    float angle_scale; /* 右 Y 摇杆刻度/rad */
} remote_config_t;

typedef struct {
    /* 右 X、SWB 和其余辅助通道仅提供原始读数。 */
    uint16_t right_x, left_y, right_y, left_x, vra, vrb, swa, swb, swc, swd;
    float x, y;              /* 左杆平移向量，归一化到单位圆 */
    float heading_rad;       /* 右 Y 指定的相对航向，回中为 0 rad */
    bool enabled, released;  /* 原车模式把 SWA 等于阈值视为关闭 */
    bool neutral;            /* 左杆和右 Y 均在死区内 */
} remote_control_t;

extern const remote_config_t remote_config;

/* 无效或超时返回 false，运动和使能信号清零。swa 保留最后有效刻度，仅供诊断。 */
bool remote_read(const remote_config_t *cfg, const sbus_t *sbus, uint32_t now_ms,
                 remote_control_t *out);

#endif
