#ifndef DM02_CAN_FRAME_H
#define DM02_CAN_FRAME_H

#include <stdbool.h>
#include <stdint.h>

/* 经典 CAN 数据帧。id 只存标识符，不能把扩展帧标志塞进 ID 高位。
 * len 是有效字节数（0~8），与特定 HAL 版本的 DLC 编码无关。
 * 总线号和到达时间由收发层管理，便于脱离开发板测试电机协议。 */
typedef struct {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    bool extended;
} can_frame_t;

#endif
