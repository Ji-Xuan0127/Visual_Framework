/* dm02_test_pure / dvc_plotter · C11 */
#include "dvc_plotter.h"
#include <math.h>
#include <string.h>

static bool decimal(const char *p, float *out)
{
    bool negative = *p == '-';
    if (negative || *p == '+') ++p;
    bool digit = false, fraction = false;
    float v = 0, scale = 1;
    for (; *p; ++p) {
        if (*p == '.' && !fraction) {
            fraction = true;
        } else if (*p >= '0' && *p <= '9') {
            digit = true;
            if (fraction) {
                scale *= 0.1f;
                v += (float)(*p - '0') * scale;
            } else v = v*10 + (float)(*p - '0');
        } else return false;
    }
    if (!digit || !isfinite(v)) return false;
    *out = negative ? -v : v;
    return true;
}

bool plotter_feed(plotter_parser_t *p, uint8_t byte, const char *const names[],
                  size_t count, size_t *index, float *value)
{
    if (!p || !names || !index || !value) return false;
    if (byte != '#' && byte != '\r' && byte != '\n') {
        if (byte < 32 || byte > 126 || p->used >= sizeof p->buffer - 1) p->discard = true;
        if (!p->discard) p->buffer[p->used++] = (char)byte;
        return false;
    }
    const bool invalid = p->discard || !p->used;
    p->buffer[p->used] = 0;
    p->used = 0;
    p->discard = false;
    if (invalid) return false;
    char *eq = strchr(p->buffer, '=');
    if (!eq || eq == p->buffer || (size_t)(eq - p->buffer) >= PLOTTER_NAME_SIZE) return false;
    *eq++ = 0;
    for (size_t i = 0; i < count; ++i) {
        if (names[i] && strcmp(names[i], p->buffer) == 0 && decimal(eq, value)) {
            *index = i;
            return true;
        }
    }
    return false;
}

#if defined(STM32H723xx) || defined(DM02_HAL_TEST)
#include "drv_usb.h"

bool plotter_send_uart(UART_HandleTypeDef *uart, const plotter_frame_t *frame)
{
    return frame && frame->length && frame->length <= sizeof frame->data &&
           UART_Transmit_Data(uart, frame->data, frame->length) == HAL_OK;
}

bool plotter_send_usb(const plotter_frame_t *frame)
{
    return frame && frame->length && frame->length <= sizeof frame->data &&
           USB_Transmit_Data(frame->data, frame->length) == 0;
}
#endif
