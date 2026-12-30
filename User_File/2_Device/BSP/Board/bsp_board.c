#include "bsp_board.h"

#include "app_options.h"
#if APP_USE_PURE || APP_USE_BMI088
#include "bsp_bmi088_heater.h"
#endif
#include "drv_adc.h"
#include "tim.h"

/* 板上丝印顺序与定时器通道号不同。TIM1/2 都按 1 MHz 计数。 */
static const struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
} servos[] = {
    { &htim1, TIM_CHANNEL_3 },  /* PE13 */
    { &htim1, TIM_CHANNEL_1 },  /* PE9  */
    { &htim2, TIM_CHANNEL_3 },  /* PA2  */
    { &htim2, TIM_CHANNEL_1 }   /* PA0  */
};
#define SERVO_COUNT (sizeof servos / sizeof servos[0])

void board_outputs_off(void)
{
    board_power_set(BOARD_24V_0, false);
    board_power_set(BOARD_24V_1, false);
    board_power_set(BOARD_5V, false);

    /* PB1 接 24 V 加热电阻的控制端。保持关闭，避免无温度反馈时持续加热。 */
#if APP_USE_PURE || APP_USE_BMI088
    bmi088_heater_enable(false);
#else
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
#endif
    HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
    for (size_t i = 0; i < SERVO_COUNT; ++i) {
        HAL_TIM_PWM_Stop(servos[i].timer, servos[i].channel);
        __HAL_TIM_SET_COMPARE(servos[i].timer, servos[i].channel, 0U);
    }
    /* 两个定时器的所有舵机均已停止，可立即把空脉冲写入影子寄存器。 */
    htim1.Instance->EGR = TIM_EGR_UG;
    htim2.Instance->EGR = TIM_EGR_UG;
}

void board_init(void)
{
    /* Pure 原始周期 10 ms。扩展任务仍以 20 ms 控制舵机。 */
    __HAL_TIM_SET_AUTORELOAD(&htim1, 19999u);
    __HAL_TIM_SET_AUTORELOAD(&htim2, 19999u);
    board_outputs_off();
    (void)ADC_Init(&hadc1, ADC_BUFFER_SIZE);
    for (size_t i = 0; i < SERVO_COUNT; ++i) {
        /* 仅在下个周期装载新脉宽，防止中途改 CCR 产生额外边沿。 */
        __HAL_TIM_ENABLE_OCxPRELOAD(servos[i].timer, servos[i].channel);
    }
}

bool board_servo_set(uint8_t index, uint16_t pulse_us)
{
    if (index >= SERVO_COUNT || (pulse_us != 0U && (pulse_us < 500U || pulse_us > 2500U))) {
        return false;
    }
    TIM_HandleTypeDef *timer = servos[index].timer;
    const uint32_t channel = servos[index].channel;
    __HAL_TIM_SET_COMPARE(timer, channel, pulse_us);
    /* 同一个定时器的两路共享计数器。用 0% 占空比停止单路，不打断另一路。 */
    if (pulse_us == 0U || HAL_TIM_GetChannelState(timer, channel) == HAL_TIM_CHANNEL_STATE_BUSY) {
        return true;
    }
    return HAL_TIM_PWM_Start(timer, channel) == HAL_OK;
}
