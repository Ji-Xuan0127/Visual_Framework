#ifndef DM02_BSP_WS2812_H
#define DM02_BSP_WS2812_H
#include <stdbool.h>
#include <stdint.h>

typedef struct { uint8_t red, green, blue; } bsp_ws2812_color_t;
extern const bsp_ws2812_color_t WS2812_COLOR_BLACK, WS2812_COLOR_WHITE, WS2812_COLOR_RED,
    WS2812_COLOR_GREEN, WS2812_COLOR_BLUE, WS2812_COLOR_YELLOW, WS2812_COLOR_CYAN, WS2812_COLOR_MAGENTA;

/* 单颗 WS2812。亮度 0~1，SPI6 阻塞发送，建议每 10 ms 在前台调用。 */
bool bsp_ws2812_write(bsp_ws2812_color_t color, float brightness);
bool board_led_set(uint8_t red, uint8_t green, uint8_t blue);
#endif
