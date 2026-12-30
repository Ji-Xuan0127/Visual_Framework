/* dm02_test_pure / bsp_buzzer.cpp */
#include "bsp_buzzer.h"
#include "tim.h"
#include <math.h>

bool bsp_buzzer_set(float hz, float loudness)
{
    if (hz == 0.0f || loudness == 0.0f) {
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0);
        return HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2) == HAL_OK;
    }
    if (!isfinite(hz) || !isfinite(loudness) ||
        hz < 16.0f || hz > 20000.0f || loudness < 0.0f || loudness > 1.0f) {
        return false;
    }

    const uint32_t period = (uint32_t)(1000000.0f / hz + 0.5f);
    const uint32_t high = (uint32_t)((float)period * loudness * 0.5f + 0.5f);
    __HAL_TIM_SET_AUTORELOAD(&htim12, period - 1U);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, high);
    if (HAL_TIM_GetChannelState(&htim12, TIM_CHANNEL_2) == HAL_TIM_CHANNEL_STATE_BUSY) {
        return true;
    }
    htim12.Instance->EGR = TIM_EGR_UG;
    return HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2) == HAL_OK;
}

bool board_buzzer_set(uint16_t hz, uint8_t volume_pct)
{
    if (hz && volume_pct && hz < 100U) return false;
    return bsp_buzzer_set((float)hz, (float)volume_pct / 100.0f);
}
