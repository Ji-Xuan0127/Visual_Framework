#ifndef DM02_BSP_BMI088_GYRO_H
#define DM02_BSP_BMI088_GYRO_H
#include "bsp_bmi088_gyro_register.h"
#include <stdint.h>
#define BMI088_GYRO_RANGE_2000DPS 0x00u
void bmi088_decode_gyro(const uint8_t data[6], float gyro_rad_s[3]);
#endif
