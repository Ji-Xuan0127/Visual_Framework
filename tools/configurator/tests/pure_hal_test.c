/* 通过真实的 Task_Init、HAL 回调和 Task_Loop 验证空白入口及已勾选的外设。 */
#include "app_options.h"
#include "tsk_config_and_callback.h"
#include "tsk_background.h"
#include "sys_timestamp.h"
#include "drv_wdg.h"
#include "drv_adc.h"
#include "drv_can.h"
#include "drv_uart.h"
#include "drv_usb.h"
#include "drv_ospi.h"
#include "tim.h"
#include "iwdg.h"
#include <assert.h>
#include <stdio.h>

TIM_TypeDef test_tim[13];
uint32_t test_mask, test_usb_irq = 1;
#define TIMER(n) TIM_HandleTypeDef htim##n = {.Instance=&test_tim[n]}
TIMER(1); TIMER(2); TIMER(3); TIMER(4); TIMER(5); TIMER(6); TIMER(7); TIMER(8); TIMER(12);
IWDG_HandleTypeDef hiwdg1;
static unsigned timer_count, init, loops, exti, feeds, ticks[5];
static unsigned startup_beeps;
static uint32_t hal_tick;
#if APP_USE_USB_VOFA
static uint32_t usb_priority;
#endif

void test_board(void);
void test_bus(void);
void test_drive_bus(void);
void test_flash(void);

void Error_Handler(void) { assert(0); }
uint32_t HAL_GetTick(void) { return hal_tick; }
void HAL_Delay(uint32_t ms)
{
    if (htim12.ChannelState[TIM_CHANNEL_2 / 4] == HAL_TIM_CHANNEL_STATE_BUSY) {
        assert(init == 1 && !init_finished && ms == 100u);
        assert(htim12.Instance->ARR == 499u && htim12.Instance->CCR2 == 125u);
        ++startup_beeps;
    }
    hal_tick += ms;
}
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t priority, uint32_t sub)
{
#if APP_USE_USB_VOFA
    if (irq == OTG_HS_IRQn) {
        usb_priority = priority;
        return;
    }
#endif
    assert(irq == TIM5_IRQn && !priority && !sub);
}
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer)
{
    static const int order[] = {4, 5, 6, 7, 8};
    assert(timer_count < 5 && timer->Instance == &test_tim[order[timer_count++]]);
    assert(!timer->Instance->CNT && !(timer->Instance->SR & TIM_FLAG_UPDATE));
    return HAL_OK;
}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *h)
{
    assert(h == &hiwdg1);
    ++feeds;
    return HAL_OK;
}

void Task_UserInit(void)
{
    assert(!init_finished && timer_count == 5);
    HAL_TIM_PeriodElapsedCallback(&htim7);
    HAL_GPIO_EXTI_Callback(KEY__INPUT_Pin);
    assert(!exti && !feeds && !ticks[2]);
    ++init;
}
void Task_UserLoop(void) { ++loops; }
void Task_GPIO_EXTI_Callback(uint16_t pin) { assert(pin); ++exti; }
void Task10us_Callback(void) { ++ticks[0]; }
void Task3600s_Callback(void) { ++ticks[1]; }
void Task1ms_Callback(void) { ++ticks[2]; }
void Task1s_Callback(void) { ++ticks[3]; }
void Task125us_Callback(void) { ++ticks[4]; }

static void scheduler(void)
{
    for (unsigned i=4; i<=8; ++i) {
        test_tim[i].CNT = 10;
        test_tim[i].SR = TIM_FLAG_UPDATE;
    }
    Task_Init();
    Task_Init();
    assert(init_finished && init == 1 && !test_mask);
    assert(startup_beeps == 1 && htim12.ChannelState[TIM_CHANNEL_2 / 4] == HAL_TIM_CHANNEL_STATE_READY);
    assert(htim3.Instance->CCR4 == 0 && htim12.Instance->CCR2 == 0);
#if APP_USE_BACKGROUND
    const task_status_t *status = Task_Status();
    assert(status->can_ready && status->flash_ready);
#if APP_USE_USB_VOFA && APP_VOFA_COUNT == 24
    assert(!status->serial_ready); /* 诊断组注入了一次启动失败 */
#else
    assert(status->serial_ready);
#endif
    assert(status->imu_ready && status->imu_dma && !status->imu_valid);
#else
    assert(!ADC1_Manage_Object.ADC_Handler && !OSPI2_Manage_Object.OSPI_Handler);
    assert(!CAN1_Manage_Object.CAN_Handler && !UART5_Manage_Object.UART_Handler);
    assert(!USB0_Manage_Object.Callback_Function && !bmi088_stream_active());
#endif
    HAL_GPIO_EXTI_Callback(KEY__INPUT_Pin);
    assert(exti == 1);
    HAL_TIM_PeriodElapsedCallback(&htim4);
    HAL_TIM_PeriodElapsedCallback(&htim8);
    HAL_TIM_PeriodElapsedCallback(&htim6);
    TIM5->CNT = 100000;
    HAL_TIM_PeriodElapsedCallback(&htim7);
    assert(feeds == !APP_USE_BACKGROUND);
    Task_Loop();
    assert(loops == 1 && feeds == 1);
#if APP_USE_USB_VOFA
    assert(usb_priority > 5 && usb_priority < (1u << __NVIC_PRIO_BITS));
    assert(Task_Status()->serial_ready);
#endif
    TIM5->CNT = 3599999999u;
    assert(timestamp_us() == 3599999999ULL);
    TIM5->CNT = 23;
    TIM5->SR |= TIM_FLAG_UPDATE;
    assert(timestamp_us() == 3600000023ULL);
    TIM5->SR = 0;
    HAL_TIM_PeriodElapsedCallback(&htim5);
    assert(timestamp_us() == 3600000023ULL && timestamp_ms() == 3600000);
    for (unsigned i=0; i<5; ++i) assert(ticks[i] == 1);
    assert(sys_time_parts(1, -10, 7) == 990007);
    timestamp_init();
    TIM5->CNT = 101000;
}

int main(void)
{
    scheduler();
#if APP_USE_CHASSIS
    test_drive_bus();
    puts("Pure + chassis: DMA, SBUS, HWT101CT, FDCAN group, failsafe and re-arm OK");
#else
    test_board();
    test_bus();
    test_flash();
    puts(APP_USE_BACKGROUND ? "Pure + extensions HAL OK" : "Pure HAL OK");
#endif
    assert(!test_mask && test_usb_irq);
    return 0;
}
