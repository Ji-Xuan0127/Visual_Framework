#ifndef DM02_BMI088_H
#define DM02_BMI088_H

#include <stdbool.h>
#include <stdint.h>

/* 顺序均为传感器自身坐标系 X、Y、Z。装车后由应用层做安装方向变换和零偏校准。 */
typedef struct {
    float accel_mps2[3];      /* m/s²，含重力 */
    float gyro_rad_s[3];      /* rad/s */
    float temperature_c;      /* 芯片温度，单位 ℃ */
    bool temperature_valid;   /* 温度上电后有一段无效期，使用前必须检查 */
} bmi088_sample_t;

/* SPI2 模式 3，10 MHz。请在主循环开始前调用，含上电、复位等待，约 0.1 s。 */
bool bmi088_init(void);

/* 轮询读取两个芯片各自的最新样本，未做时间同步。SPI 失败时不修改输出。 */
bool bmi088_read(bmi088_sample_t *sample);

/* 可选的 EXTI + SPI2 DMA 模式。DRDY 回调只记录事件，前台轮询发起传输。
 * 流模式期间独占 SPI2，停止后可以再次同步读取。时间戳单位 μs。 */
bool bmi088_stream_start(void);
void bmi088_stream_stop(void);
bool bmi088_stream_active(void);
void bmi088_stream_exti(uint16_t pin);
bool bmi088_stream_poll(bmi088_sample_t *sample, uint64_t *gyro_us, uint64_t *accel_us);

#endif
