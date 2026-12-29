#include "bsp_bmi088.h"

#include "spi.h"
#include <string.h>

/* 寄存器与时序依据 Bosch BMI088 数据手册第 5、6 节。两颗芯片共用 SPI2。 */
typedef enum { ACCEL, GYRO } sensor_t;
static bool initialized;

static void select_chip(sensor_t chip, GPIO_PinState level)
{
    if (chip == ACCEL) {
        HAL_GPIO_WritePin(BMI088_ACCEL__SPI_CS_GPIO_Port, BMI088_ACCEL__SPI_CS_Pin, level);
    } else {
        HAL_GPIO_WritePin(BMI088_GYRO__SPI_CS_GPIO_Port, BMI088_GYRO__SPI_CS_Pin, level);
    }
}

static bool read_regs(sensor_t chip, uint8_t addr, uint8_t *out, uint16_t count)
{
    uint8_t tx[8] = { (uint8_t)(addr | 0x80U) };
    uint8_t rx[8];
    /* 加速度计在地址之后额外返回一个无效字节，陀螺仪没有此字节。 */
    const uint16_t skip = chip == ACCEL ? 2U : 1U;
    if (count > sizeof rx - skip) {
        return false;
    }
    select_chip(chip, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&hspi2, tx, rx, count + skip, 2U);
    select_chip(chip, GPIO_PIN_SET);
    if (result != HAL_OK) {
        return false;
    }
    memcpy(out, rx + skip, count);
    return true;
}

static bool write_reg(sensor_t chip, uint8_t addr, uint8_t value)
{
    uint8_t tx[] = { addr, value };
    select_chip(chip, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_Transmit(&hspi2, tx, sizeof tx, 2U);
    select_chip(chip, GPIO_PIN_SET);
    return result == HAL_OK;
}

static bool check_ids(void)
{
    /* 加速度计上电或复位后靠第一次 CS 上升沿切入 SPI，第二次读取才有效。 */
    uint8_t id;
    if (!read_regs(ACCEL, 0x00, &id, 1)) {
        return false;
    }
    HAL_Delay(1);
    return read_regs(ACCEL, 0x00, &id, 1) && id == 0x1E &&
           read_regs(GYRO, 0x00, &id, 1) && id == 0x0F;
}

static bool configure(sensor_t chip, uint8_t addr, uint8_t value, uint32_t settle_ms)
{
    uint8_t actual;
    if (!write_reg(chip, addr, value)) {
        return false;
    }
    HAL_Delay(settle_ms);
    return read_regs(chip, addr, &actual, 1) && actual == value;
}

bool bmi088_init(void)
{
    initialized = false;
    select_chip(ACCEL, GPIO_PIN_SET);
    select_chip(GYRO, GPIO_PIN_SET);
    HAL_Delay(35);
    if (!check_ids() || !write_reg(ACCEL, 0x7E, 0xB6) || !write_reg(GYRO, 0x14, 0xB6)) {
        return false;
    }
    /* 软复位后陀螺仪需要至少 30 ms。配置逐项回读，缺件或接线异常直接返回。 */
    HAL_Delay(35);
    if (!check_ids() ||
        !configure(ACCEL, 0x7D, 0x04, 5) ||  /* 开启加速度计 */
        !configure(ACCEL, 0x7C, 0x00, 5) ||  /* 退出挂起模式 */
        !configure(ACCEL, 0x40, 0xAC, 1) ||  /* 正常滤波，1600 Hz */
        !configure(ACCEL, 0x41, 0x03, 1) ||  /* ±24 g */
        !configure(GYRO,  0x0F, 0x00, 1) ||  /* ±2000 °/s */
        !configure(GYRO,  0x10, 0x81, 1)) {  /* 位 7 固定为 1，2000 Hz，带宽 230 Hz */
        return false;
    }
    HAL_Delay(5);
    initialized = true;
    return true;
}

static int16_t signed_le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

bool bmi088_read(bmi088_sample_t *sample)
{
    uint8_t accel[6], gyro[6], temp[2];
    if (!initialized || sample == NULL ||
        !read_regs(ACCEL, 0x12, accel, sizeof accel) ||
        !read_regs(GYRO, 0x02, gyro, sizeof gyro) ||
        !read_regs(ACCEL, 0x22, temp, sizeof temp)) {
        return false;
    }
    /* 若更改初始化量程，同时调整这里的两个换算系数。 */
    const float accel_scale = 24.0f * 9.80665f / 32768.0f;
    const float gyro_scale = 2000.0f * 0.01745329252f / 32768.0f;
    for (size_t i = 0; i < 3; ++i) {
        sample->accel_mps2[i] = (float)signed_le16(&accel[2 * i]) * accel_scale;
        sample->gyro_rad_s[i] = (float)signed_le16(&gyro[2 * i]) * gyro_scale;
    }
    /* 温度为高位在前的 11 位补码，每 1.28 s 更新一次，MSB=0x80 表示无效。 */
    int raw = ((int)temp[0] << 3) | (temp[1] >> 5);
    if (raw >= 1024) {
        raw -= 2048;
    }
    sample->temperature_c = 23.0f + (float)raw * 0.125f;
    sample->temperature_valid = temp[0] != 0x80 && sample->temperature_c >= -40.0f &&
                                sample->temperature_c <= 85.0f;
    return true;
}
