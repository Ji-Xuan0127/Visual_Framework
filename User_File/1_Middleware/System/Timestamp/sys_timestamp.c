#include "sys_timestamp.h"
#include "tim.h"

/* TIM5 以 1 MHz 计数，ARR = 3 599 999 999。与 FDCAN 同为最高抢占优先级，
 * 防止读时间的中断插入 HAL 清除更新标志和本模块累加小时数之间。 */
static volatile uint32_t elapsed_hours;

void timestamp_init(void)
{
    elapsed_hours = 0;
}

void timestamp_on_overflow(void)
{
    ++elapsed_hours;
}

uint64_t timestamp_us(void)
{
    uint32_t hours, count, pending;
    do {
        hours = elapsed_hours;
        count = __HAL_TIM_GET_COUNTER(&htim5);
        pending = __HAL_TIM_GET_FLAG(&htim5, TIM_FLAG_UPDATE);
        if (pending) {
            /* 硬件已回绕但中断尚未处理。重读 CNT，避免把上一小时的值加两次。 */
            count = __HAL_TIM_GET_COUNTER(&htim5);
        }
    } while (hours != elapsed_hours); /* 读取期间 TIM5 中断执行过，重新取一组。 */

    return (uint64_t)(hours + (pending ? 1u : 0u)) * 3600000000ULL + count;
}

uint32_t timestamp_ms(void)
{
    return (uint32_t)(timestamp_us() / 1000u);
}

float timestamp_seconds(void) { return (float)timestamp_us() * 1e-6f; }
float timestamp_milliseconds(void) { return (float)timestamp_us() * 1e-3f; }

void timestamp_delay_us(uint64_t us)
{
    uint64_t start = timestamp_us();
    while (timestamp_us() - start < us) {}
}

void timestamp_delay_ms(uint32_t ms) { timestamp_delay_us((uint64_t)ms * 1000); }
void timestamp_delay_s(uint32_t seconds) { timestamp_delay_us((uint64_t)seconds * 1000000); }
