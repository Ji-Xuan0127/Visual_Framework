#ifndef DM02_DVC_HWT101CT_H
#define DM02_DVC_HWT101CT_H

#include <stdbool.h>
#include <stdint.h>
#ifdef DM02_GENERATED
#include "app_config.h"
#endif

/* 原车接受帧龄恰好为 50 ms 的数据，下一毫秒判为失效。 */
#if APP_USE_CODEX_REVISE
#define HWT_TIMEOUT_MS 51u
#else
#define HWT_TIMEOUT_MS 50u
#endif

/* 只接收 HWT101CT 的 0x53 航向和 0x52 角速度，不写传感器寄存器。 */
typedef struct {
    float yaw_rad, gyro_z_rad_s;
    uint32_t yaw_ms, gyro_ms;
    bool has_yaw, has_gyro;
    uint8_t frame[11], used;
} hwt101ct_t;

void hwt101ct_feed(hwt101ct_t *imu, uint8_t byte, uint32_t now_ms);
bool hwt101ct_online(const hwt101ct_t *imu, uint32_t now_ms);

#endif
