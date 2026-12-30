#ifndef DM02_SYS_TIMESTAMP_H
#define DM02_SYS_TIMESTAMP_H

#include <stdint.h>

/* TIM5 启动后从零计时。微秒值跨小时连续，毫秒值约 49.7 天回绕一次。
 * 超时判断用 (uint32_t)(now_ms - start_ms)，不要和 HAL_GetTick() 混算。 */
void timestamp_init(void);
uint64_t timestamp_us(void);
uint32_t timestamp_ms(void);
float timestamp_seconds(void);
float timestamp_milliseconds(void);

/* 忙等只适用于已启动 TIM5 的前台，长等待应改用非阻塞定时。 */
void timestamp_delay_us(uint64_t us);
void timestamp_delay_ms(uint32_t ms);
void timestamp_delay_s(uint32_t seconds);

/* 对应 Pure 的 Class_Time，以有符号微秒保存时间间隔。 */
typedef int64_t sys_time_us_t;
static inline sys_time_us_t sys_time_parts(int32_t sec, int16_t ms, int16_t us)
{
    return (int64_t)sec * 1000000 + (int64_t)ms * 1000 + us;
}
static inline float sys_time_seconds(sys_time_us_t us) { return (float)us * 1e-6f; }
static inline float sys_time_milliseconds(sys_time_us_t us) { return (float)us * 1e-3f; }

/* 仅由 TIM5 的 3600 s 更新回调调用一次。 */
void timestamp_on_overflow(void);

#endif
