#include "bsp_board.h"

#include "adc.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"

/* 板上丝印顺序与定时器通道号不同。TIM1/2 都按 1 MHz 计数，ARR = 19999。 */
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

bool board_power_set(board_rail_t rail, bool on)
{
    const GPIO_PinState level = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    switch (rail) {
    case BOARD_24V_0:
        HAL_GPIO_WritePin(DC24_0__OUTPUT_GPIO_Port, DC24_0__OUTPUT_Pin, level);
        break;
    case BOARD_24V_1:
        HAL_GPIO_WritePin(DC24_1__OUTPUT_GPIO_Port, DC24_1__OUTPUT_Pin, level);
        break;
    case BOARD_5V:
        HAL_GPIO_WritePin(DC5__OUTPUT_GPIO_Port, DC5__OUTPUT_Pin, level);
        break;
    default:
        return false;
    }
    return true;
}

void board_outputs_off(void)
{
    board_power_set(BOARD_24V_0, false);
    board_power_set(BOARD_24V_1, false);
    board_power_set(BOARD_5V, false);

    /* PB1 接 24 V 加热电阻的控制端。保持关闭，避免无温度反馈时持续加热。 */
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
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
    board_outputs_off();
    for (size_t i = 0; i < SERVO_COUNT; ++i) {
        /* 仅在下个周期装载新脉宽，防止中途改 CCR 产生额外边沿。 */
        __HAL_TIM_ENABLE_OCxPRELOAD(servos[i].timer, servos[i].channel);
    }
}

bool board_key_pressed(void)
{
    static bool candidate;
    static bool pressed;
    static uint32_t changed_at;
    const uint32_t now = HAL_GetTick();
    const bool raw = HAL_GPIO_ReadPin(KEY__INPUT_GPIO_Port, KEY__INPUT_Pin) == GPIO_PIN_RESET;
    if (candidate != raw) {
        candidate = raw;
        changed_at = now;
    } else if ((uint32_t)(now - changed_at) >= 20U) {
        pressed = candidate;
    }
    return pressed;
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

bool board_buzzer_set(uint16_t hz, uint8_t volume_pct)
{
    if (hz == 0U || volume_pct == 0U) {
        return HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2) == HAL_OK;
    }
    if (hz < 100U || hz > 20000U || volume_pct > 100U) {
        return false;
    }

    /* TIM12 只驱动蜂鸣器。频率由 1 MHz / (ARR+1) 决定，最大响度取 50% 占空比。 */
    const uint32_t period = (1000000U + hz / 2U) / hz;
    const uint32_t high = (period * volume_pct + 199U) / 200U;
    __HAL_TIM_SET_AUTORELOAD(&htim12, period - 1U);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, high);
    if (HAL_TIM_GetChannelState(&htim12, TIM_CHANNEL_2) == HAL_TIM_CHANNEL_STATE_BUSY) {
        return true;
    }
    htim12.Instance->EGR = TIM_EGR_UG;
    return HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2) == HAL_OK;
}

bool board_battery_read(float *volts)
{
    static bool calibrated;
    if (volts == NULL) {
        return false;
    }
    if (!calibrated) {
        if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK) {
            return false;
        }
        calibrated = true;
    }
    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return false;
    }
    const bool ready = HAL_ADC_PollForConversion(&hadc1, 3U) == HAL_OK;
    const uint32_t raw = ready ? HAL_ADC_GetValue(&hadc1) : 0U;
    if (HAL_ADC_Stop(&hadc1) != HAL_OK || !ready) {
        return false;
    }
    *volts = (float)raw * (3.3f * 11.0f / 65535.0f);
    return true;
}

bool board_led_set(uint8_t red, uint8_t green, uint8_t blue)
{
    /* SPI6 为 6.25 MHz，一个字节对应一个色彩位。0/1 高电平分别为 320/800 ns。
     * 帧尾再输出 240 个全零字节，保证两次调用之间至少有 307 μs 的复位低电平。 */
    const uint8_t grb[] = { green, red, blue };
    uint8_t frame[24U + 240U] = {0};
    for (size_t i = 0; i < 24U; ++i) {
        frame[i] = (grb[i / 8U] & (0x80U >> (i % 8U))) ? 0x7CU : 0x60U;
    }
    return HAL_SPI_Transmit(&hspi6, frame, sizeof frame, 3U) == HAL_OK;
}
