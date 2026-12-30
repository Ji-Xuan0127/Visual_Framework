#ifndef DM02_DVC_PLOTTER_H
#define DM02_DVC_PLOTTER_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PLOTTER_CHANNELS 24u
#define PLOTTER_NAME_SIZE 100u
typedef struct {
    uint8_t data[2 + PLOTTER_CHANNELS * 8];
    uint16_t length;
} plotter_frame_t;

typedef struct {
    char buffer[PLOTTER_NAME_SIZE + 32];
    size_t used;
    bool discard;
} plotter_parser_t;

/* 接收 name=数值#。仅返回白名单索引和十进制数值，不直接写入任何控制变量。 */
bool plotter_feed(plotter_parser_t *parser, uint8_t byte,
                  const char *const names[], size_t count, size_t *index, float *value);

#if defined(STM32H723xx) || defined(DM02_HAL_TEST)
#include "drv_uart.h"
bool plotter_send_uart(UART_HandleTypeDef *uart, const plotter_frame_t *frame);
bool plotter_send_usb(const plotter_frame_t *frame);
#endif
#endif
