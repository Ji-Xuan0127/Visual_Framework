/* dm02_test_pure / drv_usb.cpp，CDC HS 的接收、重挂及回调共用一条路径。 */
#include "drv_usb.h"
#include "app_options.h"
#include "drv_serial.h"
#include "tsk_config_and_callback.h"
#include "sys_timestamp.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;
Struct_USB_Manage_Object USB0_Manage_Object;
_Static_assert(USB_BUFFER_SIZE >= CDC_DATA_HS_MAX_PACKET_SIZE, "USB RX buffer too small");

void USB_Init(USB_Callback callback)
{
    USB0_Manage_Object.Callback_Function = callback;
}

bool USB_TxReady(void)
{
    if (!NVIC_GetEnableIRQ(OTG_HS_IRQn) || hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED)
        return false;
    /* 断开或重新枚举会更换 CDC 实例。只屏蔽 USB 中断读取状态，
     * UART、DMA、CAN 和控制节拍在此期间仍能响应。 */
    NVIC_DisableIRQ(OTG_HS_IRQn);
    const USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    bool ready = hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc && !cdc->TxState;
    NVIC_EnableIRQ(OTG_HS_IRQn);
    return ready;
}

uint8_t USB_Transmit_Data(const uint8_t *data, uint16_t length)
{
    return CDC_Transmit_HS((uint8_t *)data, length);
}

/* 保留旧版 CDC 接收入口，独立库模式下不依赖 Serial 队列。 */
void serial_usb_rx_isr(const uint8_t *data, uint32_t len)
{
#if APP_USE_USB && !APP_USE_USB_VOFA
    serial_rx_isr(SERIAL_USB, data, len);
#else
    /* VOFA 只输出波形，不把主机输入复制到随后丢弃的串口队列。 */
    (void)data;
    (void)len;
#endif
}

uint8_t USB_ReceiveCallback(uint8_t *buffer, uint32_t length)
{
    Struct_USB_Manage_Object *obj = &USB0_Manage_Object;
    obj->Rx_Buffer_Ready = buffer;
    obj->Rx_Buffer_Active = buffer == obj->Rx_Buffer_0 ? obj->Rx_Buffer_1 : obj->Rx_Buffer_0;
    if (USBD_CDC_SetRxBuffer(&hUsbDeviceHS, obj->Rx_Buffer_Active) != USBD_OK) return USBD_FAIL;
    uint8_t result = USBD_CDC_ReceivePacket(&hUsbDeviceHS);
    if (init_finished && buffer && length && length <= USB_BUFFER_SIZE) {
        obj->Rx_Time_Stamp = timestamp_us();
        serial_usb_rx_isr(buffer, length);
        if (obj->Callback_Function) obj->Callback_Function(buffer, (uint16_t)length);
    }
    return result;
}
