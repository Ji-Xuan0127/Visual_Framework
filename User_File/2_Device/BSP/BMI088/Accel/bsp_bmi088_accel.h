#ifndef DM02_BSP_BMI088_ACCEL_H
#define DM02_BSP_BMI088_ACCEL_H
#include "bsp_bmi088_accel_register.h"
#include <stdbool.h>
#include <stdint.h>

#ifndef BMI088_GRAVITY_MPS2
#define BMI088_GRAVITY_MPS2 9.7947f
#endif
#define BMI088_ACCEL_RANGE_24G 0x03u
void bmi088_decode_accel(const uint8_t data[6], float accel_mps2[3]);
bool bmi088_decode_temperature(const uint8_t data[2], float *temperature_c);
#endif
