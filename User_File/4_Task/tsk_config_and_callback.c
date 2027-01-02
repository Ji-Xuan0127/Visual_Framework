/* dm02_test_pure / tsk_config_and_callback.cpp 的 C11 移植。
 * yssickjgd，USTC-RoboWalker (c) 2023-2024 */
#include "tsk_config_and_callback.h"

#include "app_options.h"
#include "bsp_buzzer.h"
#include "bsp_power.h"
#include "drv_wdg.h"
#include "sys_timestamp.h"
#include "tim.h"
#if APP_USE_PURE || APP_USE_BMI088
#include "bsp_bmi088_heater.h"
#endif
#if APP_USE_BACKGROUND
#include "tsk_background.h"
#endif

volatile bool init_finished;
#if APP_USE_BACKGROUND
static volatile uint32_t ticks_1ms;
#endif

/* 可在自己的 .c 中实现这些同名函数，系统计时和看门狗独立于用户回调。 */
/** 用户初始化。*/
__weak void Task_UserInit(void) {
    bsp_power_init(true, true, true);
}

/** 用户主循环。*/
__weak void Task_UserLoop(void){

}

/** GPIO 扩展中断回调。*/
__weak void Task_GPIO_EXTI_Callback(uint16_t pin) {
    (void)pin;
}

/** 10 微秒回调。*/
__weak void Task10us_Callback(void) {

}

/** 125 微秒回调。*/
__weak void Task125us_Callback(void) {

}

/** 1 毫秒回调。*/
__weak void Task1ms_Callback(void) {

}

/** 1 秒回调。*/
__weak void Task1s_Callback(void) {

}

/** 3600 秒回调。*/
__weak void Task3600s_Callback(void) {

}

static void start_timer(TIM_HandleTypeDef *timer)
{
    __HAL_TIM_SET_COUNTER(timer, 0u);
    __HAL_TIM_CLEAR_FLAG(timer, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(timer) != HAL_OK) {
        Error_Handler();
    }
}

void Task_Init(void)
{
    if (init_finished) {
        return;
    }
    timestamp_init();
    /* TIM5 与读取时间戳的 CAN、DMA 中断同优先级，避免清 UIF 到进位间被抢占。 */
    HAL_NVIC_SetPriority(TIM5_IRQn, 0, 0);
#if APP_USE_USB_VOFA
    /* UART5/7、DMA 和 CAN 为 0，TIM7 为 5。USB 调试传输允许被它们抢占。 */
    HAL_NVIC_SetPriority(OTG_HS_IRQn, 6, 0);
#endif
#if TASK_ENABLE_10US
    start_timer(&htim4);
#endif
    start_timer(&htim5);
    start_timer(&htim6);
    start_timer(&htim7);
#if TASK_ENABLE_125US
    start_timer(&htim8);
#endif
#if APP_USE_BACKGROUND
    Task_BackgroundInit();
#endif
    Task_UserInit();

    /* 用户初始化返回后短鸣一次，结束后才开放用户中断和主循环。 */
    if (board_buzzer_set(2000u, 50u)) {
        HAL_Delay(100u);
    }
    (void)board_buzzer_set(0u, 0u);
    init_finished = true;
}

void Task_Loop(void)
{
#if APP_USE_BACKGROUND
    Task_BackgroundPoll(ticks_1ms);
#endif
    Task_UserLoop();
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (init_finished) {
#if APP_USE_PURE || APP_USE_BMI088
        bmi088_stream_exti(GPIO_Pin);
#endif
        Task_GPIO_EXTI_Callback(GPIO_Pin);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (!init_finished) {
        return;
    }
    if (htim->Instance == TIM4) {
        Task10us_Callback();
    } else if (htim->Instance == TIM5) {
        timestamp_on_overflow();
        Task3600s_Callback();
    } else if (htim->Instance == TIM6) {
        Task1s_Callback();
    } else if (htim->Instance == TIM7) {
#if APP_USE_PURE || APP_USE_BMI088
        bmi088_heater_watchdog_1ms();
#endif
#if APP_USE_BACKGROUND
        /* 接入电机或遥控时，仅由正常执行的前台喂狗，避免主循环卡死仍继续输出。 */
        ++ticks_1ms;
#else
        TIM_1ms_IWDG_PeriodElapsedCallback();
#endif
        Task1ms_Callback();
    } else if (htim->Instance == TIM8) {
        Task125us_Callback();
    }
}
