#include "dvc_sbus.h"
#ifdef DM02_GENERATED
#include "app_config.h"
#endif

#include <string.h>

/* 标准 SBUS 帧长 25 字节，100000 8E2 下整帧约 3 ms。 */
enum { SBUS_START = 0x0F, SBUS_END = 0x00, SBUS_GAP_MS = 4 };

bool sbus_online(const sbus_t *s, uint32_t now_ms)
{
    /* 无符号差值可以跨过毫秒计数器回绕点。 */
    return s && s->valid && (uint32_t)(now_ms - s->last_good_ms) < SBUS_TIMEOUT_MS;
}

static void unpack_channels(sbus_t *s)
{
    /* 第 1~22 号字节共 176 位。按低位在前的顺序，每收齐 11 位取出一个通道。 */
    uint32_t bits = 0;
    unsigned available = 0, index = 1;
    for (unsigned ch = 0; ch < 16; ++ch) {
        while (available < 11) {
            bits |= (uint32_t)s->bytes[index++] << available;
            available += 8;
        }
        s->channels[ch] = (uint16_t)(bits & 0x7FFu);
        bits >>= 11;
        available -= 11;
    }
}

bool sbus_feed(sbus_t *s, uint8_t byte, uint32_t now_ms)
{
    if (!s) {
        return false;
    }
    if (s->used && (uint32_t)(now_ms - s->last_byte_ms) >= SBUS_GAP_MS) {
        s->used = 0; /* 断帧，不能与下一个接收周期拼接 */
        s->valid = false;
    }
    if (!s->used && byte != SBUS_START) {
        s->valid = false;
        return false;
    }
    s->last_byte_ms = now_ms;
    s->bytes[s->used++] = byte;
    if (s->used < sizeof(s->bytes)) {
        return false;
    }

    uint8_t flags = s->bytes[23];
    if (s->bytes[24] != SBUS_END || (flags & 0xF0u) != 0) {
        s->valid = false;
        /* 数据区也可能出现 0x0F。仅在校验失败时才回退，保留下一候选帧头及其后缀。 */
        unsigned start = 1;
        while (start < sizeof(s->bytes) && s->bytes[start] != SBUS_START) {
            ++start;
        }
        s->used = (uint8_t)(sizeof(s->bytes) - start);
        memmove(s->bytes, s->bytes + start, s->used);
        return false;
    }

    s->used = 0;
    s->frame_lost = (flags & 0x04u) != 0;
    s->failsafe = (flags & 0x08u) != 0;
    if (s->failsafe) {
        s->valid = false;
        return false;
    }
    if (s->frame_lost) {
#if !APP_USE_CODEX_REVISE
        s->valid = false;
#endif
        /* Codex_Revise 丢帧沿用上次有效值，绝不延长 100 ms 时限。 */
        return false;
    }
    unpack_channels(s);
    s->ch17 = (flags & 0x01u) != 0;
    s->ch18 = (flags & 0x02u) != 0;
    s->last_good_ms = now_ms;
    s->valid = true;
    return true;
}
