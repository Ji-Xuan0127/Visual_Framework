/* dm02_test_pure / bsp_ws2812.cpp */
#include "bsp_ws2812.h"
#include "drv_spi.h"
#include <math.h>
#include <string.h>

const bsp_ws2812_color_t WS2812_COLOR_BLACK = {0, 0, 0}, WS2812_COLOR_WHITE = {255, 255, 255},
    WS2812_COLOR_RED = {255, 0, 0}, WS2812_COLOR_GREEN = {0, 255, 0}, WS2812_COLOR_BLUE = {0, 0, 255},
    WS2812_COLOR_YELLOW = {255, 255, 0}, WS2812_COLOR_CYAN = {0, 255, 255}, WS2812_COLOR_MAGENTA = {255, 0, 255};

bool bsp_ws2812_write(bsp_ws2812_color_t color, float brightness)
{
    if (!isfinite(brightness) || brightness < 0.0f || brightness > 1.0f || SPI6_Manage_Object.busy) {
        return false;
    }
    if (!SPI6_Manage_Object.SPI_Handler && !SPI_Init(&hspi6, NULL)) return false;
    const uint8_t grb[] = { (uint8_t)(color.green * brightness), (uint8_t)(color.red * brightness),
                            (uint8_t)(color.blue * brightness) };
    uint8_t *frame = SPI6_Manage_Object.Tx_Buffer;
    /* 沿用 Pure 的颜色位编码，并在帧尾输出至少 300 μs 低电平。 */
    enum { DATA = 24, RESET_BYTES = 240 };
    _Static_assert(DATA + RESET_BYTES <= SPI_BUFFER_SIZE, "WS2812 buffer");
    for (size_t i = 0; i < DATA; ++i) {
        frame[i] = (grb[i / 8U] & (0x80U >> (i % 8U))) ? 0x78U : 0x60U;
    }
    memset(frame + DATA, 0, RESET_BYTES);
    return SPI_Transmit_Data(&hspi6, NULL, 0, GPIO_PIN_SET, DATA + RESET_BYTES) == HAL_OK;
}

bool board_led_set(uint8_t red, uint8_t green, uint8_t blue)
{
    return bsp_ws2812_write((bsp_ws2812_color_t){red, green, blue}, 1.0f);
}
