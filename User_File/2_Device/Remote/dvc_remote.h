#ifndef DM02_DVC_REMOTE_H
#define DM02_DVC_REMOTE_H

#include "dvc_sbus.h"

/* FS-i6X 的十个功能对应 SBUS CH1~16，配置中的编号从 1 开始。 */
typedef struct {
    uint8_t right_x, left_y, right_y, left_x, vra, vrb, swa, swb, swc, swd;
    uint16_t left_x_mid, left_y_mid, right_x_mid, right_y_mid;
    int8_t left_x_dir, left_y_dir, right_x_dir, right_y_dir, swa_dir, swb_dir;
    uint16_t stick_range, dead_zone, switch_mid, timeout_ms;
    float angle_scale; /* 固定航向模式，摇杆刻度/rad */
} remote_config_t;

typedef struct {
    uint16_t right_x, left_y, right_y, left_x, vra, vrb, swa, swb, swc, swd;
    float x, y, turn;        /* 平移向量和角速度指令，归一化到单位圆和 ±1 */
    float heading_rad;       /* 右 Y 杆指定的传感器航向 */
    bool enabled, released;  /* SWA 恰好在阈值时两者均为 false */
    bool fixed_heading;      /* SWB，配合航向传感器使用 */
    bool neutral;            /* 角速度模式所用的三轴均在死区内 */
} remote_control_t;

extern const remote_config_t remote_config;

/* 复用现有的逐字节 SBUS 解码和断帧保护。无效或超时清零输出。 */
bool remote_read(const remote_config_t *cfg, const sbus_t *sbus, uint32_t now_ms,
                 remote_control_t *out);

#endif
