#include "dvc_sbus.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* 第二个 0x0F 是正常通道数据，不能被误认成下一帧起点。 */
static const uint8_t packet[25] = {
    0x0F, 0x0F, 0x08, 0xC0, 0xFF, 0x47, 0x62, 0x45, 0x00, 0x3C, 0x00, 0x80,
    0xAC, 0x98, 0x78, 0x55, 0x55, 0x35, 0x12, 0x1A, 0x15, 0xCD, 0xFF, 0x01, 0x00
};

static bool feed_frame(sbus_t *s, const uint8_t *data, uint32_t now)
{
    for (unsigned i = 0; i < 24; ++i) {
        assert(!sbus_feed(s, data[i], now));
    }
    return sbus_feed(s, data[24], now);
}

static void test_channels_and_timeout(void)
{
    sbus_t s = {0};
    const uint16_t expected[] = {15, 1, 2047, 291, 1110, 0, 15, 1024,
                                 172, 1811, 1365, 682, 291, 564, 837, 2046};
    assert(!sbus_online(&s, 0));
    assert(!sbus_online(NULL, 0) && !sbus_feed(NULL, 0, 0));
    assert(feed_frame(&s, packet, 0));
    assert(sbus_online(&s, 0) && s.ch17 && !s.ch18);
    assert(memcmp(s.channels, expected, sizeof(expected)) == 0);
    assert(sbus_online(&s, SBUS_TIMEOUT_MS - 1));
    assert(!sbus_online(&s, SBUS_TIMEOUT_MS));
    assert(feed_frame(&s, packet, UINT32_MAX - 30));
    assert(sbus_online(&s, 68) && !sbus_online(&s, 69));
}

static void test_safety_flags(void)
{
    sbus_t s = {0};
    uint8_t modified[25];
    memcpy(modified, packet, sizeof(packet));
    modified[1] = 88;
    assert(feed_frame(&s, packet, 0));
    modified[23] = 4;
    assert(!feed_frame(&s, modified, 10));
    assert(!sbus_online(&s, 10) && s.frame_lost && !s.failsafe);
    modified[23] = 8;
    assert(!feed_frame(&s, modified, 20));
    assert(!sbus_online(&s, 20) && !s.frame_lost && s.failsafe);
    assert(s.channels[0] == 15 && s.last_good_ms == 0);
    modified[23] = 2;
    assert(feed_frame(&s, modified, 30));
    assert(sbus_online(&s, 30) && !s.frame_lost && !s.failsafe);
    assert(!s.ch17 && s.ch18 && s.channels[0] == 88);
    modified[23] = 0x10;
    assert(!feed_frame(&s, modified, 40) && !sbus_online(&s, 40));
}

static void test_resync(void)
{
    sbus_t s = {0};
    assert(!sbus_feed(&s, 0x55, 10));
    assert(feed_frame(&s, packet, 10));
    for (unsigned i = 0; i < 24; ++i) {
        assert(!sbus_feed(&s, packet[i], 11));
    }
    /* 上一帧丢了末字节，紧接着输入完整下一帧。 */
    assert(feed_frame(&s, packet, 12));
    for (unsigned i = 0; i < 24; ++i) {
        assert(!sbus_feed(&s, packet[i], 13));
    }
    assert(!sbus_feed(&s, packet[24], 22)); /* 晚到的尾字节不能补全超时的残帧 */
    assert(!sbus_online(&s, 22));
    assert(feed_frame(&s, packet, 25));
    uint8_t broken[25];
    memcpy(broken, packet, sizeof(packet));
    broken[24] = 0xFF;
    assert(!feed_frame(&s, broken, 31) && !sbus_online(&s, 31));
    assert(feed_frame(&s, packet, 32) && sbus_online(&s, 32));
}

int main(void)
{
    test_channels_and_timeout();
    test_safety_flags();
    test_resync();
    puts("SBUS tests passed");
    return 0;
}
