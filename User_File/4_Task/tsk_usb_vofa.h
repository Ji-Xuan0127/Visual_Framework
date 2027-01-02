#ifndef DM02_TSK_USB_VOFA_H
#define DM02_TSK_USB_VOFA_H

#include "app_options.h"
#include <stdint.h>

#if APP_USE_USB_VOFA
/* 信号名与网页清单对应。具体通道号由生成表的下标决定。 */
typedef enum {
    VOFA_SIG_RIGHT_X, VOFA_SIG_LEFT_Y, VOFA_SIG_RIGHT_Y, VOFA_SIG_LEFT_X,
    VOFA_SIG_VRA, VOFA_SIG_VRB, VOFA_SIG_SWA, VOFA_SIG_SWB, VOFA_SIG_SWC, VOFA_SIG_SWD,
    VOFA_SIG_VX, VOFA_SIG_VY, VOFA_SIG_W, VOFA_SIG_SPEED,
    VOFA_SIG_WHEEL_1, VOFA_SIG_WHEEL_2, VOFA_SIG_WHEEL_3, VOFA_SIG_WHEEL_4,
    VOFA_SIG_YAW, VOFA_SIG_TARGET_YAW, VOFA_SIG_OMEGA_REF, VOFA_SIG_GYRO_Z,
    VOFA_SIG_DRIVE_STATE, VOFA_SIG_MISSED_TICKS
} vofa_signal_t;

extern const vofa_signal_t usb_vofa_channels[APP_VOFA_COUNT];
void usb_vofa_tick(uint32_t ticks_1ms, uint32_t now_ms);
#endif

#endif
