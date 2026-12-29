#ifndef DM02_SYS_TIMESTAMP_H
#define DM02_SYS_TIMESTAMP_H

#include <stdint.h>

/* TIM5 启动后从零计时。微秒值跨小时连续，毫秒值约 49.7 天回绕一次。
 * 超时判断用 (uint32_t)(now_ms - start_ms)，不要和 HAL_GetTick() 混算。 */
uint64_t timestamp_us(void);
uint32_t timestamp_ms(void);

/* 仅由 TIM5 的 3600 s 更新回调调用一次。 */
void timestamp_on_overflow(void);

#endif
