/* dm02_test_pure / bsp_bmi088_accel · C11 */
#include "bsp_bmi088_accel.h"
void bmi088_decode_accel(const uint8_t data[6], float accel_mps2[3])
{
    if (!data || !accel_mps2) return;
    const float scale = 24.0f * BMI088_GRAVITY_MPS2 / 32768.0f;
    for (unsigned i = 0; i < 3; ++i) {
        int16_t raw = (int16_t)((uint16_t)data[2*i] | ((uint16_t)data[2*i+1] << 8));
        accel_mps2[i] = (float)raw * scale;
    }
}

bool bmi088_decode_temperature(const uint8_t data[2], float *temperature_c)
{
    if (!data || !temperature_c) return false;
    /* 高位在前的 11 位补码。MSB=0x80 为芯片上电时的无效温度。 */
    int raw = ((int)data[0] << 3) | (data[1] >> 5);
    if (raw >= 1024) raw -= 2048;
    *temperature_c = 23.0f + (float)raw * 0.125f;
    return data[0] != 0x80 && *temperature_c >= -40.0f && *temperature_c <= 85.0f;
}
