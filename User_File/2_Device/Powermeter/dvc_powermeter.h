#ifndef DM02_DVC_POWERMETER_H
#define DM02_DVC_POWERMETER_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define POWERMETER_HEADER 0xabu
#define POWERMETER_TIMEOUT_MS 100u
typedef struct {
    float current_a, voltage_v, power_w;
    uint32_t last_ms;
    bool online;
    uint8_t buffer[14], used;
} powermeter_t;

/* UART 按字节输入，接受分包和粘包。Pure 只校验帧头，如发送端支持负载字节和可启用校验。 */
bool powermeter_feed(powermeter_t *meter, uint8_t byte, uint8_t header,
                     bool checksum, uint32_t now_ms);
/* 先在调用处匹配 CAN 总线和 ID，再传入 8 字节的小端浮点负载。 */
bool powermeter_can(powermeter_t *meter, const uint8_t *data, size_t length, uint32_t now_ms);
bool powermeter_online(powermeter_t *meter, uint32_t now_ms);
#endif
