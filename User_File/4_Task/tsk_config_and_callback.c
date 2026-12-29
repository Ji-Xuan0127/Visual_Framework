#include "tsk_config_and_callback.h"

#include "sys_timestamp.h"
#include "tim.h"

static volatile bool init_finished;
static volatile uint32_t ticks_1ms;

/* 五个回调都在中断中执行，默认留空。耗时操作放到主循环，避免阻塞其他中断。 */

/* TIM4，每 10 μs 调用一次。 */
__weak void Task10us_Callback(void)
{
}

/* TIM8，每 125 μs 调用一次。 */
__weak void Task125us_Callback(void)
{
}

/* TIM7，每 1 ms 调用一次。 */
__weak void Task1ms_Callback(void)
{
}

/* TIM6，每 1 s 调用一次。 */
__weak void Task1s_Callback(void)
{
}

/* TIM5，每 3600 s 调用一次。 */
__weak void Task3600s_Callback(void)
{
}

static void start_timer(TIM_HandleTypeDef *timer)
{
    /* 清除初始化装载预分频器时产生的更新标志，避免启动瞬间误触发回调。 */
    __HAL_TIM_SET_COUNTER(timer, 0u);
    __HAL_TIM_CLEAR_FLAG(timer, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(timer) != HAL_OK) {
        Error_Handler();
    }
}

void Task_Init(void)
{
    start_timer(&htim5); /* CAN 从第一帧起就使用 TIM5 时间戳 */
    Task_BackgroundInit();

    start_timer(&htim6);
    start_timer(&htim7);
#if TASK_ENABLE_125US
    start_timer(&htim8);
#endif
#if TASK_ENABLE_10US
    start_timer(&htim4);
#endif
    init_finished = true;
}

void Task_Loop(void)
{
    Task_BackgroundPoll(ticks_1ms);
}

/* 计时维护放在分发处。替换任一业务回调都不会影响时间戳和主循环节拍。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (!init_finished) {
        return;
    }
    if (htim->Instance == TIM4) {
        Task10us_Callback();
    } else if (htim->Instance == TIM8) {
        Task125us_Callback();
    } else if (htim->Instance == TIM7) {
        ++ticks_1ms;
        Task1ms_Callback();
    } else if (htim->Instance == TIM6) {
        Task1s_Callback();
    } else if (htim->Instance == TIM5) {
        timestamp_on_overflow();
        Task3600s_Callback();
    }
}
