/* 在 Pure 和 Pure + CAN1 + UART5/7 + USB 下运行同一套真实驱动回调。 */
#include "app_options.h"
#include "drv_can.h"
#include "drv_uart.h"
#include "drv_usb.h"
#include "usbd_cdc_if.h"
#include "tsk_config_and_callback.h"
#include "sys_timestamp.h"
#include <assert.h>
#include <string.h>
#if APP_USE_CHASSIS
#include "sbus_test_frame.h"
#include "tsk_background.h"
#include "tsk_chassis_action.h"
#include "tim.h"
#include <math.h>
static uint8_t wheel_frame[8];
#endif

static FDCAN_GlobalTypeDef can_hw[3];
FDCAN_HandleTypeDef hfdcan1 = {.Instance=&can_hw[0], .Init.AutoRetransmission=ENABLE};
FDCAN_HandleTypeDef hfdcan2 = {.Instance=&can_hw[1], .Init.AutoRetransmission=ENABLE};
FDCAN_HandleTypeDef hfdcan3 = {.Instance=&can_hw[2], .Init.AutoRetransmission=ENABLE};
static unsigned starts, received, aborted, sent;
static FDCAN_RxHeaderTypeDef header;
static uint8_t payload[8] = {42, 1, 2, 3, 4, 5, 6, 7};

HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h)
{
    assert(h == &hfdcan1 && h->Init.AutoRetransmission == DISABLE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{
    assert(h && !f->FilterIndex && f->IdType == FDCAN_STANDARD_ID && f->FilterConfig == FDCAN_FILTER_TO_RXFIFO0);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t std, uint32_t ext,
                                               uint32_t sr, uint32_t er)
{
    assert(std == FDCAN_REJECT && sr == FDCAN_REJECT_REMOTE && er == FDCAN_REJECT_REMOTE);
    assert(ext == ((h == &hfdcan1 && APP_USE_CAN1) ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT));
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t events, uint32_t buffers)
{
    assert(h && events & FDCAN_IT_RX_FIFO0_NEW_MESSAGE && events & FDCAN_IT_BUS_OFF && !buffers);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    assert(h);
    ++starts;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo)
{
    assert(h && fifo == FDCAN_RX_FIFO0);
    return 1;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo,
                                         FDCAN_RxHeaderTypeDef *out, uint8_t *data)
{
    assert(h && fifo == FDCAN_RX_FIFO0);
    *out = header;
    memcpy(data, payload, sizeof payload);
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) { return h ? 1 : 0; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *tx,
                                                const uint8_t *bytes)
{
    assert(h && tx->DataLength == 8 && tx->FDFormat == FDCAN_CLASSIC_CAN);
#if APP_USE_CHASSIS
    assert(h == &hfdcan1 && tx->Identifier == 0x200);
    memcpy(wheel_frame, bytes, sizeof wheel_frame);
#else
    assert(!memcmp(bytes, payload, 8));
#endif
    assert(tx->IdType == (tx->Identifier > 0x7ff ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID));
    if (tx->Identifier == 0x1fe) assert(h == &hfdcan1 && !APP_USE_CAN1);
    ++sent;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t buffers)
{
    assert(h == &hfdcan1 && buffers == 5);
    ++aborted;
    return HAL_OK;
}
static void on_can(const FDCAN_RxHeaderTypeDef *rx, const uint8_t *data)
{
    assert(rx->Identifier == header.Identifier && data[0] == 42 && rx->DataLength == 8);
    ++received;
}
static void can_test(void)
{
    assert(!sent && starts == APP_USE_CAN1);
    assert(CAN_Init(&hfdcan1, on_can) && CAN_Init(&hfdcan2, on_can));
    assert(starts == 2 && !CAN_Init(NULL, on_can));
    assert(hfdcan2.Init.AutoRetransmission == ENABLE);
    assert(hfdcan1.Init.AutoRetransmission == (APP_USE_CAN1 ? DISABLE : ENABLE));
    header = (FDCAN_RxHeaderTypeDef){.Identifier = APP_USE_CAN1 ? 0x18000011 : 0x201,
        .DataLength=8, .IdType=APP_USE_CAN1 ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID};
    init_finished = false;
    memcpy(CAN1_0x1fe_Tx_Data, payload, sizeof payload);
    assert(!CAN2_0x1fe_Tx_Data[0] && !CAN3_0x1fe_Tx_Data[0]);
    TIM_1ms_CAN_PeriodElapsedCallback();
    assert(!sent);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(!received);
    init_finished = true;
    TIM_100us_CAN_PeriodElapsedCallback();
    assert(!sent);
    TIM_1ms_CAN_PeriodElapsedCallback();
    assert(sent == !APP_USE_CAN1);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(received == 1 && CAN1_Manage_Object.Rx_Timestamp == timestamp_us());
    can_rx_t rx;
#if APP_USE_CAN1
    assert(can_read(CAN_BUS_1, &rx) && rx.frame.extended && rx.frame.id == header.Identifier);
    assert(rx.received_ms == timestamp_ms() && !memcmp(rx.frame.data, payload, 8));
    assert(can_send(CAN_BUS_1, &rx.frame));
#endif
    assert(!can_read(CAN_BUS_1, &rx));
    header.DataLength = 9;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
    can_stats_t stats;
    assert(can_get_stats(CAN_BUS_1, &stats) && stats.rx_dropped == 2 && received == 1);
    assert(CAN_Transmit_Data(&hfdcan2, 0x200, payload, 8) == HAL_OK);
    assert(CAN_Transmit_Data(&hfdcan2, 0x800, payload, 8) == HAL_ERROR);
    assert(CAN_Transmit_Data(&hfdcan2, 1, payload, 9) == HAL_ERROR);
    can_hw[0].PSR = FDCAN_PSR_BO;
    can_hw[0].TXBRP = 5;
    HAL_FDCAN_ErrorStatusCallback(&hfdcan1, FDCAN_IT_BUS_OFF);
    assert(aborted == 1 && !CAN_Init(&hfdcan1, on_can));
    assert(CAN_Transmit_Data(&hfdcan1, 0x200, payload, 8) == HAL_ERROR);
    TIM_1ms_CAN_PeriodElapsedCallback();
    assert(sent == 2 && can_get_stats(CAN_BUS_1, &stats) && stats.bus_off);
}

static DMA_Stream_TypeDef streams[4];
static DMA_HandleTypeDef dma[4] = {
    {.Instance=&streams[0], .State=HAL_DMA_STATE_READY}, {.Instance=&streams[1], .State=HAL_DMA_STATE_READY},
    {.Instance=&streams[2], .State=HAL_DMA_STATE_READY}, {.Instance=&streams[3], .State=HAL_DMA_STATE_READY}
};
UART_HandleTypeDef huart1 = {.hdmarx=&dma[0], .hdmatx=&dma[3], .gState=HAL_UART_STATE_READY};
UART_HandleTypeDef huart5 = {.hdmarx=&dma[1]};
UART_HandleTypeDef huart7 = {.hdmarx=&dma[2]};
UART_HandleTypeDef huart2, huart3, huart10;
static const uint8_t *transmit;
static unsigned bytes_seen;
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *h)
{
    assert(h->Init.Mode == DMA_CIRCULAR && h->Init.FIFOMode == DMA_FIFOMODE_DISABLE);
    h->State = HAL_DMA_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h)
{
    h->RxState = HAL_UART_STATE_READY;
    h->hdmarx->State = HAL_DMA_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *data, uint16_t len)
{
    assert(h->RxState == HAL_UART_STATE_READY && len == UART_BUFFER_SIZE);
#if APP_USE_USB_VOFA && APP_VOFA_COUNT == 24
    /* 启动时第一次挂接失败，随后 HAL 恢复。上层不能永久缓存首次失败。 */
    static bool failed_once;
    if (h == &huart5 && !failed_once) {
        failed_once = true;
        return HAL_ERROR;
    }
#endif
    h->pRxBuffPtr = data;
    h->RxState = HAL_UART_STATE_BUSY_RX;
    h->hdmarx->State = HAL_DMA_STATE_BUSY;
    DMA_Stream_TypeDef *regs = h->hdmarx->Instance;
    regs->NDTR = len;
    regs->CR = DMA_IT_HT;
    return HAL_OK;
}
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(const UART_HandleTypeDef *h)
{
    return h->RxEventType;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, const uint8_t *data, uint16_t len)
{
    assert(len == 1 && h == &huart1);
    transmit = data;
    return HAL_OK;
}
static void on_uart(const uint8_t *data, uint16_t len)
{
    assert(data && len);
    bytes_seen += len;
}
static void uart_test(void)
{
    assert(UART_Init(&huart1, on_uart) && !(streams[0].CR & DMA_IT_HT));
    uint8_t *buf = huart1.pRxBuffPtr;
    buf[0] = 7;
    huart1.RxEventType = HAL_UART_RXEVENT_HT;
    HAL_UARTEx_RxEventCallback(&huart1, 1);
    assert(!bytes_seen && buf == huart1.pRxBuffPtr);
    huart1.RxEventType = HAL_UART_RXEVENT_IDLE;
    huart1.RxState = HAL_UART_STATE_READY;
    HAL_UARTEx_RxEventCallback(&huart1, 1);
    assert(bytes_seen == 1 && buf != huart1.pRxBuffPtr && UART1_Manage_Object.Rx_Buffer_Ready[0] == 7);
    assert(UART1_Manage_Object.Rx_Time_Stamp == timestamp_us());
    huart1.RxState = HAL_UART_STATE_READY;
    dma[0].State = HAL_DMA_STATE_READY;
    HAL_UART_ErrorCallback(&huart1);
    assert(huart1.RxState == HAL_UART_STATE_BUSY_RX);
    uint8_t byte = 48;
    assert(UART_Transmit_Data(&huart1, &byte, 1) == HAL_OK);
    byte = 23;
    assert(*transmit == 48);
    assert(UART_Transmit_Data(&huart5, &byte, 1) == HAL_ERROR);
    assert(!UART_Init(NULL, NULL) && !UART_Init(&huart3, NULL));
#if APP_USE_UART5
    assert(UART_Init(&huart5, on_uart) && UART5_Manage_Object.stream && (streams[1].CR & DMA_IT_HT));
    uint8_t *rx = huart5.pRxBuffPtr, copy[UART_BUFFER_SIZE+3];
    for (unsigned i=0; i<UART_BUFFER_SIZE; ++i) rx[i] = (uint8_t)i;
    streams[1].NDTR = UART_BUFFER_SIZE / 2;
    HAL_UARTEx_RxEventCallback(&huart5, UART_BUFFER_SIZE / 2);
    HAL_UARTEx_RxEventCallback(&huart5, UART_BUFFER_SIZE / 2);
    streams[1].NDTR = UART_BUFFER_SIZE - 3;
    HAL_UARTEx_RxEventCallback(&huart5, UART_BUFFER_SIZE);
    HAL_UARTEx_RxEventCallback(&huart5, 3);
    assert(bytes_seen == sizeof copy + 1);
    assert(serial_read(SERIAL_UART5, copy, sizeof copy) == sizeof copy);
    for (unsigned i=0; i<sizeof copy; ++i) assert(copy[i] == (uint8_t)i);
    assert(!serial_read(SERIAL_UART5, copy, sizeof copy));
    huart5.RxState = HAL_UART_STATE_READY;
    dma[1].State = HAL_DMA_STATE_ABORT;
    HAL_UART_ErrorCallback(&huart5);
    UART_Poll();
    assert(huart5.RxState == HAL_UART_STATE_READY && serial_rx_dropped(SERIAL_UART5) == 1);
    dma[1].State = HAL_DMA_STATE_READY;
    UART_Poll();
    assert(huart5.RxState == HAL_UART_STATE_BUSY_RX);
#endif
}

USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t *usb_rx, *usb_tx;
#if APP_USE_USB_VOFA
static unsigned usb_bytes, usb_frames;
static bool moving;
#endif
static unsigned usb_events;
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *h, uint8_t *buffer, uint32_t len)
{
    assert(h == &hUsbDeviceHS && len <= APP_TX_DATA_SIZE);
    usb_tx = buffer;
#if APP_USE_USB_VOFA
    usb_bytes = len;
#endif
    return USBD_OK;
}
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *h, uint8_t *buffer)
{
    assert(h == &hUsbDeviceHS);
    usb_rx = buffer;
    return USBD_OK;
}
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *h)
{
    assert(h == &hUsbDeviceHS && !test_usb_irq);
#if APP_USE_USB_VOFA
    ++usb_frames;
#endif
    return USBD_OK;
}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *h)
{
    assert(h == &hUsbDeviceHS && usb_rx);
    return USBD_OK;
}
static void on_usb(const uint8_t *data, uint16_t n)
{
    assert(data != usb_rx && n == 3 && data[2] == 9);
    ++usb_events;
}
static void usb_test(void)
{
    static USBD_CDC_HandleTypeDef cdc;
    USB_Init(on_usb);
    assert(USBD_Interface_fops_HS.Init() == USBD_OK);
    uint8_t *buf = usb_rx;
    uint32_t len = 3;
    buf[2] = 9;
    assert(USBD_Interface_fops_HS.Receive(buf, &len) == USBD_OK && usb_events == 1 && usb_rx != buf);
    assert(USB0_Manage_Object.Rx_Time_Stamp == timestamp_us());
#if APP_USE_USB
    uint8_t copy[3];
    assert(serial_read(SERIAL_USB, copy, sizeof copy) == 3 && copy[2] == 9);
    assert(!serial_read(SERIAL_USB, copy, sizeof copy));
#endif
    /* 旧工程可能从自己的 CDC 回调调用此入口。它只投递字节，不重复触发 Pure 监听。 */
    serial_usb_rx_isr(buf, len);
    assert(usb_events == 1);
#if APP_USE_USB
    assert(serial_read(SERIAL_USB, copy, sizeof copy) == 3 && !memcmp(copy, buf, 3));
    assert(!serial_read(SERIAL_USB, copy, sizeof copy));
#endif
    assert(USB_Transmit_Data(buf, 3) == USBD_FAIL && test_usb_irq);
    hUsbDeviceHS.pClassData = &cdc;
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    assert(USB_Transmit_Data(buf, 3) == USBD_OK && test_usb_irq && buf != usb_tx && usb_tx[2] == 9);
    cdc.TxState = 1;
    assert(USB_Transmit_Data(buf, 3) == USBD_BUSY && test_usb_irq);
}

void test_bus(void)
{
    can_test();
    uart_test();
    usb_test();
}

#if APP_USE_CHASSIS
/* 只模拟硬件写内存和触发 IRQ。保留实际的 DMA 游标、串口队列、CAN 队列和前台调度。 */
static void dma_input(UART_HandleTypeDef *uart, const uint8_t *data, size_t length)
{
    DMA_Stream_TypeDef *regs = uart->hdmarx->Instance;
    assert(uart->RxState == HAL_UART_STATE_BUSY_RX && regs->NDTR);
    for (size_t i = 0; i < length; ++i) {
        uart->pRxBuffPtr[UART_BUFFER_SIZE - regs->NDTR] = data[i];
        if (--regs->NDTR == 0) {
            regs->NDTR = UART_BUFFER_SIZE;
            HAL_UARTEx_RxEventCallback(uart, UART_BUFFER_SIZE);
        } else if (regs->NDTR == UART_BUFFER_SIZE / 2) {
            HAL_UARTEx_RxEventCallback(uart, UART_BUFFER_SIZE / 2);
        }
    }
    HAL_UARTEx_RxEventCallback(uart, UART_BUFFER_SIZE - regs->NDTR);
}

static void drive_tick(bool enable, int right_y, bool flip, uint8_t flags)
{
    TIM5->CNT += 1000;
    uint16_t channels[16] = {flip ? 2047 : 0, 1025, 1016 + right_y, 1027,
                             250, 300, enable ? 1807 : 240, flip ? 0 : 2047};
    uint8_t wit[22] = {0x55, 0x53, [10] = 0xa8, 0x55, 0x52, [21] = 0xa7};
#if APP_USE_USB_VOFA
    if (moving) {
        channels[1] += 219;  /* Y = 0.3 */
        channels[3] -= 292;  /* X = 0.4 */
        wit[7] = 0x20;
        wit[10] += wit[7];   /* 航向 45°，更新校验和 */
        wit[18] = 1;
        wit[21] += wit[18];  /* Z 轴角速度 2000 / 128 °/s */
    }
#endif
    uint8_t sbus[25];
    pack_sbus(sbus, channels, flags);
    dma_input(&huart5, sbus, sizeof sbus);
    dma_input(&huart7, wit, sizeof wit);
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
#if APP_USE_USB_VOFA
        if (moving) {
            int rpm = (i % 2 ? -60 : 60) * (int)(i + 1);
            payload[2] = (uint16_t)rpm >> 8;
            payload[3] = (uint8_t)rpm;
        }
#endif
        header = (FDCAN_RxHeaderTypeDef){.Identifier=0x201+i, .DataLength=8, .IdType=FDCAN_STANDARD_ID};
        HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    }
    HAL_TIM_PeriodElapsedCallback(&htim7);
    Task_Loop();
}

void test_drive_bus(void)
{
#if APP_USE_USB_VOFA
    static USBD_CDC_HandleTypeDef cdc;
    hUsbDeviceHS.pClassData = &cdc;
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    serial_usb_rx_isr((const uint8_t *)"?", 1);
    uint8_t ignored;
    assert(!serial_read(SERIAL_USB, &ignored, 1));
#endif
    memset(payload, 0, sizeof payload);
    const uint8_t stop[8] = {0};
    const chassis_status_t *s = chassis_status();
    /* 注册手写监听不能重启 DMA 或抢走遥控器数据。 */
    assert(UART_Init(&huart5, on_uart) && starts == 1 && sent == APP_CHASSIS_DEFAULT);
    drive_tick(true, 0, false, 0);
    assert(Task_Status()->heading_online && Task_Status()->remote_online && !s->armed);
    assert(sent == 2 * APP_CHASSIS_DEFAULT && !memcmp(wheel_frame, stop, 8));
    drive_tick(false, 0, false, 0);
    drive_tick(true, 0, true, 0);
    assert(s->running && s->command.w_rad_s == 0 && !memcmp(wheel_frame, stop, 8));
#if APP_USE_USB_VOFA
    assert(!usb_frames); /* 前 4 拍无输出，不能混入 ? 诊断文本。 */
#endif
    /* 让两个 512 字节 DMA 缓冲区跨过半满、全满和 IDLE，右 X、SWB 每帧翻转。 */
    for (unsigned i = 0; i < 32; ++i) {
        unsigned before = sent;
        drive_tick(true, 124, i % 2, 0);
        assert(bytes_seen == 25 * (i + 4) && s->running && sent == before + 1);
        assert(fabsf(s->heading.target_rad - 124.0f / 247.168263f) < 0.0001f);
        assert(s->command.w_rad_s < 0);
        for (unsigned j = 0; j < CHASSIS_WHEELS; ++j) {
            int16_t raw = (int16_t)((wheel_frame[2*j] << 8) | wheel_frame[2*j+1]);
            /* 这里独立力臂用例为 X 型麦轮。顺时针旋转，左前和左后为正。 */
            bool positive = chassis_config.individual_arms && (j == 0 || j == 3);
            assert(positive ? raw > 0 : raw < 0);
        }
        if (CHASSIS_WHEELS == 3) assert(wheel_frame[6] == 0 && wheel_frame[7] == 0);
        if (!chassis_config.individual_arms)
            for (unsigned j = 1; j < CHASSIS_WHEELS; ++j) assert(!memcmp(wheel_frame, wheel_frame + 2*j, 2));
#if APP_USE_USB_VOFA
        if (i == 0) {
            assert(usb_frames == 1 && usb_bytes == (APP_VOFA_COUNT + 1) * sizeof(float));
            float f[APP_VOFA_COUNT];
            memcpy(f, usb_tx, sizeof f);
            assert(!memcmp(usb_tx + sizeof f, (uint8_t[]){0,0,0x80,0x7f}, 4));
            const float rc[] = {0,1025,1140,1027,250,300,1807,2047,0,0};
            assert(!memcmp(f, rc, sizeof rc));
            assert(f[10]==0 && f[11]==0 && f[12]==s->command.w_rad_s && f[13]==0);
            const unsigned yaw = 14 + CHASSIS_WHEELS;
            for (unsigned j=14; j<=yaw; ++j) assert(f[j]==0);
            assert(fabsf(f[yaw+1]-124.0f/4.3139f)<0.0001f && f[yaw+2]==s->heading.reference_rad_s && f[yaw+3]==0);
#if APP_VOFA_COUNT == 24
            assert(f[22] == 0 && f[23] == 0);
#endif
            cdc.TxState=1;
        } else if (i == 5) {
            float right_x;
            memcpy(&right_x,usb_tx,sizeof right_x);
            assert(usb_frames==1 && right_x==0); /* 本拍右 X 翻转，忙时在途帧不可改写。 */
            cdc.TxState=0;
        } else if (i == 10) assert(usb_frames==2);
#endif
    }
    unsigned before = sent;
    drive_tick(false, 124, false, 0x08); /* 失控帧里的低档不能覆盖最后有效高档 */
    assert(Task_Status()->controller.swa == 1807 && !Task_Status()->controller.enabled);
    assert(!Task_Status()->controller.released && !Task_Status()->remote_online);
    assert(!s->armed && sent > before && !memcmp(wheel_frame, stop, 8));
    drive_tick(true, 0, false, 0);
    assert(!s->armed);
    drive_tick(false, 0, false, 0);
    drive_tick(true, 0, true, 0);
    assert(s->running);
    HAL_UART_ErrorCallback(&huart5);
    drive_tick(true, 124, false, 0);
    assert(!s->armed && !Task_Status()->remote_online && !memcmp(wheel_frame, stop, 8));
    drive_tick(true, 0, false, 0);
    assert(Task_Status()->remote_online && !s->armed);
#if APP_USE_USB_VOFA
    /* 同时验证轮序、反馈方向、减速比和指令单位。 */
    drive_tick(false, 0, false, 0);
    drive_tick(true, 0, false, 0);
    moving = true;
    unsigned previous_frames = usb_frames;
    for (unsigned i = 0; i < 5; ++i) drive_tick(true, 0, false, 0);
    assert(s->running && usb_frames == previous_frames + 1);
    const unsigned yaw = 14 + CHASSIS_WHEELS;
    float f[18 + CHASSIS_WHEELS];
    memcpy(f, usb_tx, sizeof f);
    assert(fabsf(f[10] - 1.368f) < 0.0001f && fabsf(f[11] - 1.026f) < 0.0001f);
    assert(fabsf(f[13] - 1.71f) < 0.0001f);
    for (unsigned i = 0; i < CHASSIS_WHEELS; ++i) {
        float omega = (i % 2 ? -1.0f : 1.0f) * (i + 1) * 6.2831853f * 187 / 3591;
        assert(fabsf(f[14 + i] - omega) < 0.0001f);
    }
    assert(fabsf(f[yaw] - 45) < 0.0001f && f[yaw+1] == 0);
    assert(fabsf(f[yaw+3] - 34.90658504f / 128) < 0.0001f);

    /* 电脑未连接、已连接但不读、临时禁用 USB IRQ、重新枚举。每段跨过
     * 遥控、航向和电机超时时间，检查每一拍都有非零的轮组电流帧。 */
    for (unsigned phase = 0; phase < 4; ++phase) {
        hUsbDeviceHS.dev_state = phase ? USBD_STATE_CONFIGURED : USBD_STATE_DEFAULT;
        hUsbDeviceHS.pClassData = phase ? &cdc : NULL;
        cdc.TxState = phase == 1;
        test_usb_irq = phase != 2;
        previous_frames = usb_frames;
        for (unsigned i = 0; i < 150; ++i) {
            before = sent;
            serial_usb_rx_isr((const uint8_t *)"?", 1);
            drive_tick(true, 0, i % 2, 0);
            assert(s->running && Task_Status()->remote_online && Task_Status()->heading_online);
            assert(sent == before + 1 && memcmp(wheel_frame, stop, 8));
            assert(test_usb_irq == (phase != 2));
        }
        assert(usb_frames == previous_frames + (phase == 3 ? 150 / APP_VOFA_PERIOD_MS : 0));
    }
    /* 丢拍时只追上控制，不发送当前波形，也不在下一拍补发。 */
    previous_frames = usb_frames;
    for (unsigned i = 0; i < APP_VOFA_PERIOD_MS; ++i)
        HAL_TIM_PeriodElapsedCallback(&htim7);
    TIM5->CNT += 1000 * APP_VOFA_PERIOD_MS;
    Task_Loop();
    drive_tick(true, 0, false, 0);
    assert(usb_frames == previous_frames && s->running);
    drive_tick(true, 0, false, 0x08);
    assert(!s->armed && !memcmp(wheel_frame, stop, 8));
#if APP_VOFA_COUNT == 24
    for (unsigned i = 0; i < APP_VOFA_PERIOD_MS; ++i) drive_tick(true, 0, false, 0x08);
    float diag[2];
    memcpy(diag, usb_tx + sizeof f, sizeof diag);
    assert(diag[0] == 2 && diag[1] == APP_VOFA_PERIOD_MS - 1);
    float swa;
    memcpy(&swa, usb_tx + 6 * sizeof(float), sizeof swa);
    assert(swa == 1807);
    for (unsigned i = 0; i < APP_VOFA_PERIOD_MS; ++i) drive_tick(true, 0, false, 0);
    memcpy(diag, usb_tx + sizeof f, sizeof diag);
    assert(diag[0] == 10 && !s->armed); /* 恢复后仍需重新拨动 SWA */
#endif
#endif
}
#endif
