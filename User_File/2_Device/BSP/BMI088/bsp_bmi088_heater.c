/* dm02_test_pure / bsp_bmi088_heater · C11 */
#include "bsp_bmi088_heater.h"
#include "alg_basic.h"
#include "alg_pid.h"
#include "tim.h"

static volatile bool requested;
static volatile uint16_t remaining_ms;
static alg_pure_pid_t pid = {
    .kp = 100.0f, .ki = 10.0f, .integral_limit = 300.0f, .output_limit = 500.0f
};

void bmi088_heater_enable(bool enabled)
{
    requested = false;
    remaining_ms = 0;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    (void)HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);
    alg_pure_pid_reset(&pid);
    requested = enabled;
}

void bmi088_heater_watchdog_1ms(void)
{
    if (remaining_ms && --remaining_ms == 0) {
        requested = false;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    }
}

bool bmi088_heater_update(const bmi088_sample_t *s, float volts)
{
    if (!requested) return false;
    if (!s || !s->temperature_valid || !isfinite(s->temperature_c) ||
        s->temperature_c < -40.0f || s->temperature_c >= 55.0f ||
        !isfinite(volts) || volts < 12.0f || volts > 30.0f) {
        bmi088_heater_enable(false);
        return false;
    }
    float power = 1000.0f;
    if (s->temperature_c >= 45.0f &&
        !alg_pure_pid_step(&pid, 50.0f, s->temperature_c, 0.128f, &power)) {
        bmi088_heater_enable(false);
        return false;
    }
    if (s->temperature_c >= 50.0f) {
        power = 0;
        alg_pure_pid_reset(&pid);
    }
    float compare = alg_clamp(power * (25.2f * 25.2f) / (volts * volts), 0, 10000);
    if (HAL_TIM_GetChannelState(&htim3, TIM_CHANNEL_4) != HAL_TIM_CHANNEL_STATE_BUSY &&
        HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK) {
        bmi088_heater_enable(false);
        return false;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (requested) {
        remaining_ms = 250;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint32_t)compare);
    }
    __set_PRIMASK(mask);
    return requested;
}
