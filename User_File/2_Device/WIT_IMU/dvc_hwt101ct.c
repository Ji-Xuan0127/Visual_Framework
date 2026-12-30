/* RC_Chassis_11.2 / WIT_IMU/dvc_hwt101ct.cpp 接收部分的 C 移植。
 * syhanjin, USTC-RoboWalker (c) 2026 */
#include "dvc_hwt101ct.h"

#include <string.h>

bool hwt101ct_online(const hwt101ct_t *imu, uint32_t now_ms)
{
    return imu && imu->has_yaw && imu->has_gyro &&
           now_ms - imu->yaw_ms < HWT_TIMEOUT_MS && now_ms - imu->gyro_ms < HWT_TIMEOUT_MS;
}

void hwt101ct_feed(hwt101ct_t *imu, uint8_t byte, uint32_t now_ms)
{
    if (!imu || (!imu->used && byte != 0x55)) {
        return;
    }
    uint8_t *f = imu->frame;
    f[imu->used++] = byte;
    if (imu->used < sizeof imu->frame) {
        return;
    }
    uint8_t sum = 0;
    for (unsigned i = 0; i < 10; ++i) {
        sum += f[i];
    }
    if (sum != f[10]) {
        /* 丢掉坏帧开头，保留从下一个 0x55 开始的后缀。 */
        unsigned start = 1;
        while (start < sizeof imu->frame && f[start] != 0x55) {
            ++start;
        }
        imu->used -= start;
        memmove(f, f + start, imu->used);
        return;
    }
    imu->used = 0;
    int32_t raw = f[6] | (f[7] << 8);
    float fraction = (raw >= 32768 ? raw - 65536 : raw) / 32768.0f;
    if (f[1] == 0x53) {
        imu->yaw_rad = fraction * 3.14159265359f;
        imu->yaw_ms = now_ms;
        imu->has_yaw = true;
    } else if (f[1] == 0x52) {
        imu->gyro_z_rad_s = fraction * 34.90658504f; /* 原始量程 ±2000 °/s */
        imu->gyro_ms = now_ms;
        imu->has_gyro = true;
    }
}
