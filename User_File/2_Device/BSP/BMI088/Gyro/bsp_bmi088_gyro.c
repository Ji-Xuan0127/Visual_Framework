/* dm02_test_pure / bsp_bmi088_gyro · C11 */
#include "bsp_bmi088_gyro.h"
#include "alg_basic.h"

void bmi088_decode_gyro(const uint8_t data[6], float gyro_rad_s[3])
{
    if (!data || !gyro_rad_s) return;
    const float scale = 2000.0f * ALG_DEG_TO_RAD / 32768.0f;
    for (unsigned i = 0; i < 3; ++i) {
        int16_t raw = (int16_t)((uint16_t)data[2*i] | ((uint16_t)data[2*i+1] << 8));
        gyro_rad_s[i] = (float)raw * scale;
    }
}
