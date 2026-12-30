/* dm02_test_pure / bsp_key.cpp */
#include "bsp_key.h"
#include "gpio.h"

static bool read_pressed(void)
{
    return HAL_GPIO_ReadPin(KEY__INPUT_GPIO_Port, KEY__INPUT_Pin) == GPIO_PIN_RESET;
}

void bsp_key_init(bsp_key_t *key)
{
    if (!key) return;
    key->previous = key->sample = read_pressed();
    key->state = key->sample ? BSP_KEY_PRESSED : BSP_KEY_FREE;
}

void bsp_key_read_50ms(bsp_key_t *key)
{
    if (key) key->sample = read_pressed();
}

bsp_key_state_t bsp_key_process_1ms(bsp_key_t *key)
{
    if (!key) return BSP_KEY_FREE;
    const bool pressed = key->sample;
    key->state = key->previous ? (pressed ? BSP_KEY_PRESSED : BSP_KEY_RELEASE)
                               : (pressed ? BSP_KEY_PRESS : BSP_KEY_FREE);
    key->previous = pressed;
    return key->state;
}

bool board_key_pressed(void)
{
    static bool candidate;
    static bool pressed;
    static uint32_t changed_at;
    const uint32_t now = HAL_GetTick();
    const bool raw = read_pressed();
    if (candidate != raw) {
        candidate = raw;
        changed_at = now;
    } else if ((uint32_t)(now - changed_at) >= 20U) {
        pressed = candidate;
    }
    return pressed;
}
