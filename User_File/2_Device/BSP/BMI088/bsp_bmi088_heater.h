#ifndef DM02_BSP_BMI088_HEATER_H
#define DM02_BSP_BMI088_HEATER_H
#include "bsp_bmi088.h"

/* 必须先由应用显式使能。128 ms 更新，250 ms 未刷新、过温、电压无效均停止。
 * 超时或故障后必须显式重新使能，默认不启动 PB1 的 24 V 加热电阻。 */
void bmi088_heater_enable(bool enabled);
bool bmi088_heater_update(const bmi088_sample_t *sample, float battery_v);
void bmi088_heater_watchdog_1ms(void);
#endif
