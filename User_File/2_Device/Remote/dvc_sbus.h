#ifndef DM02_SBUS_H
#define DM02_SBUS_H

#include <stdbool.h>
#include <stdint.h>

#define SBUS_TIMEOUT_MS 100u

/* 每个接收机使用独立的 sbus_t，初始值设为 {0}，上电默认离线。 */
typedef struct {
    uint16_t channels[16]; /* 通道 1~16 的原始值 0~2047，中位及端点需按遥控器校准 */
    bool ch17, ch18;       /* 两个数字通道 */
    bool frame_lost;       /* 接收机报告丢帧 */
    bool failsafe;         /* 接收机进入失控保护 */
    uint32_t last_good_ms; /* 最近一次可用帧的接收时间 */

    /* 以下是解析器内部状态，调用方无需修改。 */
    bool valid;
    uint32_t last_byte_ms;
    uint8_t used;
    uint8_t bytes[25];
} sbus_t;

/* UART5 接收 100000 8E2，反相处理后逐字节输入。仅新收到可用帧时返回 true。 */
bool sbus_feed(sbus_t *s, uint8_t byte, uint32_t now_ms);

/* 每次控制前检查。离线时保留上一次通道值供诊断，禁止继续用于控制。 */
bool sbus_online(const sbus_t *s, uint32_t now_ms);

#endif
