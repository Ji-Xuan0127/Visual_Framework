#ifndef DM02_DVC_HWT101CT_H
#define DM02_DVC_HWT101CT_H

#include <stdbool.h>
#include <stdint.h>

#define HWT_TIMEOUT_MS 50u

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
