#include "bsp_bmi088.h"

#include "bsp_bmi088_accel.h"
#include "bsp_bmi088_gyro.h"
#include "drv_spi.h"
#include "sys_timestamp.h"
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
    if (!read_regs(ACCEL, BMI_ACC_CHIP_ID, &id, 1)) {
        return false;
    }
    HAL_Delay(1);
    return read_regs(ACCEL, BMI_ACC_CHIP_ID, &id, 1) && id == 0x1E &&
           read_regs(GYRO, BMI_GYR_CHIP_ID, &id, 1) && id == 0x0F;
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
    if (bmi088_stream_active() || SPI2_Manage_Object.busy) return false;
    initialized = false;
    select_chip(ACCEL, GPIO_PIN_SET);
    select_chip(GYRO, GPIO_PIN_SET);
    HAL_Delay(35);
    if (!check_ids() || !write_reg(ACCEL, BMI_ACC_RESET, 0xB6) || !write_reg(GYRO, BMI_GYR_RESET, 0xB6)) {
        return false;
    }
    /* 软复位后陀螺仪需要至少 30 ms。配置逐项回读，缺件或接线异常直接返回。 */
    HAL_Delay(35);
    if (!check_ids() ||
        !configure(ACCEL, BMI_ACC_PWR_CTRL, 0x04, 5) ||
        !configure(ACCEL, BMI_ACC_PWR_CONF, 0x00, 5) ||
        !configure(ACCEL, BMI_ACC_CONF, 0xAC, 1) || /* 正常滤波，1600 Hz */
        !configure(ACCEL, BMI_ACC_RANGE, BMI088_ACCEL_RANGE_24G, 1) ||
        !configure(GYRO, BMI_GYR_RANGE, BMI088_GYRO_RANGE_2000DPS, 1) ||
        !configure(GYRO, BMI_GYR_BANDWIDTH, 0x81, 1)) { /* 2000 Hz，带宽 230 Hz */
        return false;
    }
    HAL_Delay(5);
    initialized = true;
    return true;
}

bool bmi088_read(bmi088_sample_t *sample)
{
    uint8_t accel[6], gyro[6], temp[2];
    if (!initialized || !sample || bmi088_stream_active() || SPI2_Manage_Object.busy ||
        !read_regs(ACCEL, BMI_ACC_X, accel, sizeof accel) ||
        !read_regs(GYRO, BMI_GYR_X, gyro, sizeof gyro) ||
        !read_regs(ACCEL, BMI_ACC_TEMP, temp, sizeof temp)) {
        return false;
    }
    bmi088_decode_accel(accel, sample->accel_mps2);
    bmi088_decode_gyro(gyro, sample->gyro_rad_s);
    sample->temperature_valid = bmi088_decode_temperature(temp, &sample->temperature_c);
    return true;
}

/* 两颗芯片各自的 DRDY 使用 PE10、PE12。只在前台串行申请共享的 SPI2。 */
typedef enum { NONE, READ_ACCEL, READ_GYRO, READ_TEMP } request_t;
static struct {
    volatile bool active, complete;
    volatile uint64_t requested[2];
    request_t transfer;
    uint64_t started, ready, last_temp, last_gyro, last_accel, last_delivered;
    bmi088_sample_t latest;
} stream;

static void received(uint8_t *tx, uint8_t *rx, uint16_t sent, uint16_t count)
{
    (void)tx;
    (void)rx;
    /* SPI 管理缓冲在下一次提交前归当前传输所有。中断内不做浮点计算。 */
    if (stream.active && (sent == 1 || sent == 2) && (count == 6 || count == 2))
        stream.complete = true;
}

bool bmi088_stream_active(void)
{
    return stream.active;
}

static void disable_drdy(void)
{
    (void)write_reg(ACCEL, BMI_ACC_INT_MAP, 0);
    (void)write_reg(GYRO, BMI_GYR_INT_CTRL, 0);
}

bool bmi088_stream_start(void)
{
    if (!initialized || stream.active || SPI2_Manage_Object.busy || SPI2_Manage_Object.Callback_Function ||
        !hspi2.hdmatx || !hspi2.hdmarx || !SPI_Init(&hspi2, received)) return false;
    if (!configure(ACCEL, BMI_ACC_INT1_CTRL, 0x08, 1) ||
        !configure(ACCEL, BMI_ACC_INT_MAP, 0x04, 1) ||
        !configure(GYRO, BMI_GYR_INT_IO, 0x0c, 1) ||
        !configure(GYRO, BMI_GYR_INT_MAP, 0x01, 1) ||
        !configure(GYRO, BMI_GYR_INT_CTRL, 0x80, 1)) {
        disable_drdy();
        (void)SPI_Init(&hspi2, NULL);
        return false;
    }
    memset(&stream, 0, sizeof stream);
    stream.started = timestamp_us();
    stream.active = true;
    return true;
}

void bmi088_stream_stop(void)
{
    if (!stream.active) return;
    stream.active = false;
    (void)SPI_Abort(&hspi2);
    disable_drdy();
    (void)SPI_Init(&hspi2, NULL);
}

void bmi088_stream_exti(uint16_t pin)
{
    if (!stream.active) return;
    if (pin == BMI088_ACCEL__INTERRUPT_Pin) stream.requested[ACCEL] = timestamp_us();
    if (pin == BMI088_GYRO__INTERRUPT_Pin) stream.requested[GYRO] = timestamp_us();
}

static void collect(uint64_t now)
{
    if (stream.transfer == NONE) return;
    if (SPI2_Manage_Object.busy) {
        if (now - stream.started <= 1000u) return;
        (void)SPI_Abort(&hspi2);
    }
    const uint8_t *data = SPI2_Manage_Object.Rx_Buffer;
    if (stream.complete) {
        if (stream.transfer == READ_GYRO) {
            bmi088_decode_gyro(data+1, stream.latest.gyro_rad_s);
            stream.last_gyro = stream.ready;
        } else if (stream.transfer == READ_ACCEL) {
            bmi088_decode_accel(data+2, stream.latest.accel_mps2);
            stream.last_accel = stream.ready;
        } else {
            stream.latest.temperature_valid = bmi088_decode_temperature(data+2, &stream.latest.temperature_c);
            stream.last_temp = now;
        }
    }
    stream.transfer = NONE;
}

static void request_next(uint64_t now)
{
    if (stream.transfer != NONE || SPI2_Manage_Object.busy) return;
    /* 32 位内核读取两个 64 位时间戳，避免 EXTI 在复制及清标志间抢占。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint64_t a = stream.requested[ACCEL], g = stream.requested[GYRO];
    sensor_t chip = g && (!a || g < a) ? GYRO : ACCEL;
    stream.ready = stream.requested[chip];
    stream.requested[chip] = 0;
    __set_PRIMASK(mask);

    if (stream.ready) stream.transfer = chip == GYRO ? READ_GYRO : READ_ACCEL;
    else if (!stream.last_temp || now - stream.last_temp >= 128000u) stream.transfer = READ_TEMP;
    else return;

    uint8_t address = chip == GYRO ? BMI_GYR_X : stream.transfer == READ_TEMP ? BMI_ACC_TEMP : BMI_ACC_X;
    SPI2_Manage_Object.Tx_Buffer[0] = address | 0x80u;
    SPI2_Manage_Object.Tx_Buffer[1] = 0;
    stream.complete = false;
    stream.started = now;
    if (SPI_Transmit_Receive_Data(&hspi2,
            chip == GYRO ? BMI088_GYRO__SPI_CS_GPIO_Port : BMI088_ACCEL__SPI_CS_GPIO_Port,
            chip == GYRO ? BMI088_GYRO__SPI_CS_Pin : BMI088_ACCEL__SPI_CS_Pin, GPIO_PIN_RESET,
            chip == GYRO ? 1 : 2, stream.transfer == READ_TEMP ? 2 : 6) != HAL_OK) {
        stream.transfer = NONE;
    }
}

bool bmi088_stream_poll(bmi088_sample_t *sample, uint64_t *gyro_us, uint64_t *accel_us)
{
    if (!stream.active || !sample || !gyro_us || !accel_us) return false;
    uint64_t now = timestamp_us();
    collect(now);
    request_next(now);
    if (!stream.last_accel || stream.last_gyro <= stream.last_delivered ||
        stream.last_accel > stream.last_gyro || now - stream.last_accel > 10000u ||
        now - stream.last_gyro > 10000u) return false;
    stream.last_delivered = stream.last_gyro;
    *sample = stream.latest;
    if (!stream.last_temp || now - stream.last_temp > 300000u) sample->temperature_valid = false;
    *gyro_us = stream.last_gyro;
    *accel_us = stream.last_accel;
    return true;
}
