/* dm02_test_pure / bsp_power.cpp */
#include "bsp_power.h"
#include "gpio.h"
#include "drv_adc.h"

void bsp_power_init(bool dc24_0, bool dc24_1, bool dc5)
{
    board_power_set(BOARD_24V_0, dc24_0);
    board_power_set(BOARD_24V_1, dc24_1);
    board_power_set(BOARD_5V, dc5);
}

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

bool board_battery_read(float *volts)
{
    uint16_t raw;
    if (!volts || !ADC_Average(&ADC1_Manage_Object, &raw)) {
        return false;
    }
    *volts = (float)raw * (3.3f * 11.0f / 65536.0f);
    return true;
}
