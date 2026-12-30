#ifndef DM02_SBUS_TEST_FRAME_H
#define DM02_SBUS_TEST_FRAME_H

#include <stdint.h>
#include <string.h>

static void pack_sbus(uint8_t frame[25], const uint16_t channels[16], uint8_t flags)
{
    memset(frame, 0, 25);
    frame[0] = 0x0f;
    for (unsigned i = 0; i < 176; ++i) {
        frame[1+i/8] |= ((channels[i/11] >> (i%11)) & 1u) << (i%8);
    }
    frame[23] = flags;
}

#endif
