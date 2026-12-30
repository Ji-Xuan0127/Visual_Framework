#include "app_options.h"
#include "bsp_board.h"
#include "bsp_bmi088_accel.h"
#include "bsp_bmi088_gyro.h"
#include "bsp_bmi088_heater.h"
#include "drv_adc.h"
#include "drv_spi.h"
#include "tsk_config_and_callback.h"
#include "tim.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static DMA_HandleTypeDef spi_rx, spi_tx, adc_dma;
SPI_HandleTypeDef hspi2 = {.hdmarx=&spi_rx, .hdmatx=&spi_tx};
SPI_HandleTypeDef hspi6;
ADC_HandleTypeDef hadc1 = {.DMA_Handle=&adc_dma};
static GPIO_PinState key = GPIO_PIN_SET;
static uint16_t pins = BMI088_ACCEL__SPI_CS_Pin | BMI088_GYRO__SPI_CS_Pin;
static uint8_t accel[128] = {[BMI_ACC_CHIP_ID]=0x1e, [BMI_ACC_Z+1]=5};
static uint8_t gyro[128] = {[BMI_GYR_CHIP_ID]=0x0f, [BMI_GYR_X+1]=1};
static unsigned adc_starts, spi_abort;
static bool fail_dma;

GPIO_PinState HAL_GPIO_ReadPin(const GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == KEY__INPUT_GPIO_Port && pin == KEY__INPUT_Pin);
    return key;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value)
{
    assert(port == GPIOC);
    if (value == GPIO_PIN_SET) pins |= pin;
    else pins &= ~pin;
}

HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t mode, uint32_t single)
{
    assert(h == &hadc1 && mode == ADC_CALIB_OFFSET && single == ADC_SINGLE_ENDED);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *data, uint32_t len)
{
    assert(h == &hadc1 && data && len == ADC_BUFFER_SIZE);
    ++adc_starts;
    return HAL_OK;
}

HAL_TIM_ChannelStateTypeDef HAL_TIM_GetChannelState(const TIM_HandleTypeDef *h, uint32_t channel)
{
    return h->ChannelState[channel/4];
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t channel)
{
    h->ChannelState[channel/4] = HAL_TIM_CHANNEL_STATE_BUSY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *h, uint32_t channel)
{
    h->ChannelState[channel/4] = HAL_TIM_CHANNEL_STATE_READY;
    return HAL_OK;
}

static uint8_t *selected(void)
{
    bool a = !(pins & BMI088_ACCEL__SPI_CS_Pin), g = !(pins & BMI088_GYRO__SPI_CS_Pin);
    assert(a != g);
    return a ? accel : gyro;
}
HAL_SPI_StateTypeDef HAL_SPI_GetState(const SPI_HandleTypeDef *h)
{
    assert(h == &hspi2 || h == &hspi6);
    return HAL_SPI_STATE_READY;
}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *h, const uint8_t *data, uint16_t n, uint32_t timeout)
{
    assert(timeout);
    if (h == &hspi6) {
        assert(n == 264 && data[0] == 0x60 && data[8] == 0x78 && !data[n-1]);
    } else {
        assert(h == &hspi2 && n == 2 && data[0] < 128);
        selected()[data[0]] = data[1];
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx,
                                         uint16_t n, uint32_t timeout)
{
    assert(h == &hspi2 && timeout && (tx[0] & 0x80));
    uint8_t *regs = selected();
    unsigned skip = regs == accel ? 2 : 1;
    assert(n > skip && n <= 8);
    memcpy(rx + skip, regs + (tx[0] & 0x7f), n - skip);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h, const uint8_t *tx,
                                             uint8_t *rx, uint16_t n)
{
    return fail_dma ? HAL_ERROR : HAL_SPI_TransmitReceive(h, tx, rx, n, 2);
}
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *h, const uint8_t *tx, uint16_t n)
{
    assert(h == &hspi2 && tx && n);
    return fail_dma ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *h)
{
    assert(h == &hspi2);
    ++spi_abort;
    return HAL_OK;
}

static void extra_spi_callback(uint8_t *tx, uint8_t *rx, uint16_t sent, uint16_t count)
{
    (void)tx; (void)rx; (void)sent; (void)count;
    assert(0);
}

static void test_sensor(void)
{
    bmi088_sample_t s;
    uint64_t g, a;
    if (bmi088_stream_active()) bmi088_stream_stop();
    assert(bmi088_init() && bmi088_read(&s));
    assert(s.gyro_rad_s[0] > 0 && s.accel_mps2[2] > 9 && s.temperature_valid);
    assert(SPI_Init(&hspi2, extra_spi_callback) && !bmi088_stream_start());
    assert(SPI_Init(&hspi2, NULL));
    assert(bmi088_stream_start() && !bmi088_read(&s));
    assert(!SPI_Init(&hspi2, extra_spi_callback));
    TIM5->CNT = 120000;
    HAL_GPIO_EXTI_Callback(BMI088_ACCEL__INTERRUPT_Pin);
    TIM5->CNT += 50;
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_stream_poll(&s, &g, &a) && SPI2_Manage_Object.busy && selected() == accel);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(!bmi088_stream_poll(&s, &g, &a) && SPI2_Manage_Object.busy && selected() == gyro);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(bmi088_stream_poll(&s, &g, &a) && a == 120000 && g == 120050);
    assert(s.gyro_rad_s[0] > 0 && s.accel_mps2[2] > 9 && !s.temperature_valid);
    assert(SPI2_Manage_Object.busy && selected() == accel);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(!bmi088_stream_poll(&s, &g, &a));
    TIM5->CNT += 500;
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_stream_poll(&s, &g, &a) && SPI2_Manage_Object.busy);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(bmi088_stream_poll(&s, &g, &a) && s.temperature_valid && s.temperature_c == 23);
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_stream_poll(&s, &g, &a));
    unsigned before = spi_abort;
    TIM5->CNT += 2000;
    assert(!bmi088_stream_poll(&s, &g, &a) && spi_abort == before+1 && !SPI2_Manage_Object.busy);
    bmi088_stream_stop();
    assert(bmi088_read(&s));
    fail_dma = true;
    assert(SPI_Transmit_Data(&hspi2, GPIOC, BMI088_ACCEL__SPI_CS_Pin, GPIO_PIN_RESET, 1) == HAL_ERROR);
    assert((pins & BMI088_ACCEL__SPI_CS_Pin) && !SPI2_Manage_Object.busy);
    assert(SPI_Transmit_Data(&hspi2, NULL, 0, GPIO_PIN_SET, SPI_BUFFER_SIZE+1) == HAL_ERROR);
    accel[0] = 0;
    assert(!bmi088_init() && !bmi088_read(&s));
}

void test_board(void)
{
    const uint16_t rails = DC24_0__OUTPUT_Pin | DC24_1__OUTPUT_Pin | DC5__OUTPUT_Pin;
    assert(!(pins & rails) && adc_starts == !!APP_USE_BACKGROUND);
    board_init();
    assert(adc_starts == 1 && htim1.Instance->ARR == 19999);
    assert(!ADC_Init(&hadc1, ADC_BUFFER_SIZE+1));
    float volts;
    assert(!board_battery_read(&volts));
    for (unsigned i=0; i<ADC_BUFFER_SIZE; ++i) ADC1_Manage_Object.ADC_Data[i] = 32768;
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    ADC1_Manage_Object.ADC_Data[0] = 0; /* 下一轮 DMA 已经覆盖最前面一个样本。 */
    HAL_ADC_ConvCpltCallback(&hadc1);
    assert(board_battery_read(&volts) && fabsf(volts - 18.15f) < 0.001f);
    HAL_Delay(ADC_AVERAGE_TIMEOUT_MS);
    assert(!board_battery_read(&volts));
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    HAL_ADC_ConvCpltCallback(&hadc1);
    assert(board_battery_read(&volts));
    HAL_ADC_ErrorCallback(&hadc1);
    assert(!board_battery_read(&volts));
    bsp_key_t k;
    bsp_key_init(&k);
    key = GPIO_PIN_RESET;
    bsp_key_read_50ms(&k);
    assert(bsp_key_process_1ms(&k) == BSP_KEY_PRESS);
    assert(bsp_key_process_1ms(&k) == BSP_KEY_PRESSED && !board_key_pressed());
    HAL_Delay(20);
    assert(board_key_pressed());
    key = GPIO_PIN_SET;
    bsp_key_read_50ms(&k);
    assert(bsp_key_process_1ms(&k) == BSP_KEY_RELEASE && bsp_key_process_1ms(&k) == BSP_KEY_FREE);
    bsp_power_init(true, false, true);
    assert((pins & rails) == (DC24_0__OUTPUT_Pin | DC5__OUTPUT_Pin));
    assert(!board_servo_set(1, 2700) && board_servo_set(0, 1500) && htim1.Instance->CCR3 == 1500);
    assert(board_buzzer_set(1000, 50) && htim12.Instance->CCR2 == 250);
    assert(!bsp_buzzer_set(NAN, 0.4f) && board_led_set(255, 0, 0));
    bmi088_sample_t sample = {.temperature_c=25, .temperature_valid=true};
    assert(!bmi088_heater_update(&sample, 25.2f));
    bmi088_heater_enable(true);
    assert(bmi088_heater_update(&sample, 25.2f) && htim3.Instance->CCR4 > 0);
    for (unsigned i=0; i<250; ++i) HAL_TIM_PeriodElapsedCallback(&htim7);
    assert(!htim3.Instance->CCR4 && !bmi088_heater_update(&sample, 25.2f));
    bmi088_heater_enable(true);
    assert(!bmi088_heater_update(&sample, 0) && !htim3.Instance->CCR4);
    sample.temperature_c = 55;
    bmi088_heater_enable(true);
    assert(!bmi088_heater_update(&sample, 25.2f) && !htim3.Instance->CCR4);
    board_outputs_off();
    assert(!(pins & rails) && !htim1.Instance->CCR3 && !htim12.Instance->CCR2);
    test_sensor();
}
