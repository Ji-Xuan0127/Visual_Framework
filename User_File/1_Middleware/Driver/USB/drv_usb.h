#ifndef DM02_DRV_USB_H
#define DM02_DRV_USB_H

#include <stdbool.h>
#include <stdint.h>

#define USB_BUFFER_SIZE 512u
typedef void (*USB_Callback)(const uint8_t *data, uint16_t length);
typedef struct Struct_USB_Manage_Object {
    USB_Callback Callback_Function;
    uint8_t Rx_Buffer_0[USB_BUFFER_SIZE], Rx_Buffer_1[USB_BUFFER_SIZE];
    uint8_t *Rx_Buffer_Active, *Rx_Buffer_Ready;
    uint64_t Rx_Time_Stamp;
} Struct_USB_Manage_Object;
extern Struct_USB_Manage_Object USB0_Manage_Object;

void USB_Init(USB_Callback callback);
/* 主循环采样前的快速判断。实际提交时 CDC 还会再次检查连接及忙状态。 */
bool USB_TxReady(void);
uint8_t USB_Transmit_Data(const uint8_t *data, uint16_t length);
uint8_t USB_ReceiveCallback(uint8_t *buffer, uint32_t length);
#endif
