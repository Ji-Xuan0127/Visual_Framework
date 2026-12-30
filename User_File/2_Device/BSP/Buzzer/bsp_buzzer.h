#ifndef DM02_BSP_BUZZER_H
#define DM02_BSP_BUZZER_H
#include <stdbool.h>
#include <stdint.h>

/* TIM12，16~20000 Hz，响度 0~1，任一值为 0 即静音。 */
bool bsp_buzzer_set(float hz, float loudness);
/* 兼容原有整数接口，100~20000 Hz，响度 0~100%。 */
bool board_buzzer_set(uint16_t hz, uint8_t volume_pct);
#endif
