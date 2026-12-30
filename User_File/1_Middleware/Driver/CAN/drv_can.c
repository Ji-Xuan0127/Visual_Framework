#include "drv_can.h"

#include "app_options.h"
#include "fdcan.h"
#include "sys_timestamp.h"
#include "tsk_config_and_callback.h"
#include <string.h>

#define QUEUE_SIZE 64u

/* 工程使用 CubeH7 1.13.1，DLC 由 HAL 内部移位。换旧版 HAL 时必须同步适配。 */
_Static_assert(FDCAN_DLC_BYTES_8 == 8u, "请检查当前 HAL 的 DLC 编码");

typedef struct {
    FDCAN_HandleTypeDef *hal;
    Struct_CAN_Manage_Object *object;
    can_rx_t queue[QUEUE_SIZE];
    volatile uint32_t head;    /* 唯一写入者为该路中断 */
    volatile uint32_t tail;    /* 唯一写入者为主循环 */
    volatile uint32_t dropped;
    volatile bool bus_off;
    uint32_t tx_failed;
    bool ready, queued;
    volatile uint32_t received;
} channel_t;

Struct_CAN_Manage_Object CAN1_Manage_Object, CAN2_Manage_Object, CAN3_Manage_Object;
/* 保留每路总线独立的 8 字节缓冲，未引用的实例由链接器移除。 */
uint8_t CAN1_0x1fe_Tx_Data[8], CAN2_0x1fe_Tx_Data[8], CAN3_0x1fe_Tx_Data[8];
uint8_t CAN1_0x1ff_Tx_Data[8], CAN2_0x1ff_Tx_Data[8], CAN3_0x1ff_Tx_Data[8];
uint8_t CAN1_0x200_Tx_Data[8], CAN2_0x200_Tx_Data[8], CAN3_0x200_Tx_Data[8];
uint8_t CAN1_0x2fe_Tx_Data[8], CAN2_0x2fe_Tx_Data[8], CAN3_0x2fe_Tx_Data[8];
uint8_t CAN1_0x2ff_Tx_Data[8], CAN2_0x2ff_Tx_Data[8], CAN3_0x2ff_Tx_Data[8];
uint8_t CAN1_0x3fe_Tx_Data[8], CAN2_0x3fe_Tx_Data[8], CAN3_0x3fe_Tx_Data[8];
uint8_t CAN1_0x4fe_Tx_Data[8], CAN2_0x4fe_Tx_Data[8], CAN3_0x4fe_Tx_Data[8];
__weak uint8_t CAN_Supercap_Tx_Data[8];

static channel_t channels[CAN_BUS_COUNT] = {
    [CAN_BUS_1] = { .hal = &hfdcan1, .object = &CAN1_Manage_Object },
    [CAN_BUS_2] = { .hal = &hfdcan2, .object = &CAN2_Manage_Object },
    [CAN_BUS_3] = { .hal = &hfdcan3, .object = &CAN3_Manage_Object }
};

static channel_t *from_hal(FDCAN_HandleTypeDef *hal)
{
    for (unsigned i = 0; i < CAN_BUS_COUNT; ++i) {
        if (channels[i].hal == hal) {
            return &channels[i];
        }
    }
    return NULL;
}

static bool start_bus(channel_t *ch)
{
    FDCAN_HandleTypeDef *hal = ch->hal;
    if (ch->ready) return !ch->bus_off;
    ch->object->CAN_Handler = hal;
    /* 保留 Pure 的单个标准滤波器与 Message RAM 布局。配置器管理的总线
     * 用全局筛选器接收扩展帧（高擎 S2），并禁止自动重发过期电机目标。 */
    if (ch->queued && hal->Init.AutoRetransmission != DISABLE) {
        hal->Init.AutoRetransmission = DISABLE;
        if (HAL_FDCAN_Init(hal) != HAL_OK) return false;
    }
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID, .FilterIndex = 0, .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = 0, .FilterID2 = 0
    };
    if (HAL_FDCAN_ConfigFilter(hal, &filter) != HAL_OK) {
        return false;
    }
    const uint32_t events = FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                            FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF;
    const uint32_t ext = ch->queued ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT;
    ch->ready = HAL_FDCAN_ConfigGlobalFilter(hal, FDCAN_REJECT, ext,
                      FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
                HAL_FDCAN_ActivateNotification(hal, events, 0) == HAL_OK &&
                HAL_FDCAN_Start(hal) == HAL_OK;
    return ch->ready;
}

bool CAN_Init(FDCAN_HandleTypeDef *hal, CAN_Callback callback)
{
    channel_t *ch = from_hal(hal);
    if (!ch) return false;
    ch->object->Callback_Function = callback;
    ch->queued = (APP_CAN_MASK & (1u << (ch - channels))) != 0;
    return start_bus(ch);
}

bool can_init(void)
{
    bool ok = true;
    for (unsigned i = 0; i < CAN_BUS_COUNT; ++i) {
        /* 保留 CubeMX 初始化，只启动工程勾选的 CAN 通道。 */
        if (!(APP_CAN_MASK & (1u << i))) {
            continue;
        }
        channels[i].queued = true;
        if (!start_bus(&channels[i])) ok = false;
    }
    return ok;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hal, uint32_t events)
{
    channel_t *ch = from_hal(hal);
    if (ch == NULL) {
        return;
    }
    if (events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) {
        ++ch->dropped;
    }

    /* 只取本次中断开始时已有的帧，避免高负载下一直占用中断。
     * HAL 在返回头部前已按 DLC 复制载荷，为异常 DLC 预留最大 64 字节空间。 */
    uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(hal, FDCAN_RX_FIFO0);
    for (uint32_t n = 0; n < count; ++n) {
        Struct_CAN_Manage_Object *obj = ch->object;
        if (HAL_FDCAN_GetRxMessage(hal, FDCAN_RX_FIFO0, &obj->Rx_Header, obj->Rx_Buffer) != HAL_OK) {
            ++ch->dropped;
            break;
        }
        if (!init_finished || !ch->ready || ch->bus_off) continue;
        FDCAN_RxHeaderTypeDef header = obj->Rx_Header;
        if (header.RxFrameType != FDCAN_DATA_FRAME || header.FDFormat != FDCAN_CLASSIC_CAN ||
            header.DataLength > 8u) {
            ++ch->dropped;
            continue;
        }
        obj->Rx_Timestamp = timestamp_us();
        if (obj->Callback_Function) obj->Callback_Function(&obj->Rx_Header, obj->Rx_Buffer);
        if (!ch->queued) {
            ++ch->received;
            continue;
        }
        uint32_t head = ch->head;
        if (head - ch->tail >= QUEUE_SIZE) {
            ++ch->dropped;
            continue;
        }
        can_rx_t *rx = &ch->queue[head % QUEUE_SIZE];
        rx->received_ms = (uint32_t)(obj->Rx_Timestamp / 1000u);
        rx->frame = (can_frame_t){
            .id = header.Identifier, .extended = header.IdType == FDCAN_EXTENDED_ID,
            .len = (uint8_t)header.DataLength
        };
        memcpy(rx->frame.data, obj->Rx_Buffer, rx->frame.len);
        __DMB();
        ch->head = head + 1u;
        ++ch->received;
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hal, uint32_t events)
{
    channel_t *ch = from_hal(hal);
    if (ch && (events & FDCAN_IT_BUS_OFF) && (hal->Instance->PSR & FDCAN_PSR_BO)) {
        /* 不自动恢复输出，防止接线修复后突然重发过期指令。 */
        ch->bus_off = true;
        (void)HAL_FDCAN_AbortTxRequest(hal, hal->Instance->TXBRP);
    }
}

bool can_read(can_bus_t bus, can_rx_t *rx)
{
    if ((unsigned)bus >= CAN_BUS_COUNT || !rx) {
        return false;
    }
    channel_t *ch = &channels[bus];
    uint32_t tail = ch->tail;
    if (tail == ch->head) {
        return false;
    }
    __DMB();
    *rx = ch->queue[tail % QUEUE_SIZE];
    __DMB();
    ch->tail = tail + 1u;
    return true;
}

bool can_get_stats(can_bus_t bus, can_stats_t *stats)
{
    if ((unsigned)bus >= CAN_BUS_COUNT || !stats) {
        return false;
    }
    channel_t *ch = &channels[bus];
    *stats = (can_stats_t){ch->received, ch->dropped, ch->tx_failed, ch->bus_off};
    return ch->ready;
}

bool can_send(can_bus_t bus, const can_frame_t *frame)
{
    if ((unsigned)bus >= CAN_BUS_COUNT || !frame || frame->len > 8u ||
        frame->id > (frame->extended ? 0x1FFFFFFFu : 0x7FFu)) {
        return false;
    }
    channel_t *ch = &channels[bus];
    FDCAN_TxHeaderTypeDef header = {
        .Identifier = frame->id, .IdType = frame->extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME, .DataLength = frame->len,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS
    };
    /* Bus-Off 后锁存，不恢复缓存指令。 */
    if (!ch->ready || ch->bus_off || HAL_FDCAN_GetTxFifoFreeLevel(ch->hal) == 0u ||
        HAL_FDCAN_AddMessageToTxFifoQ(ch->hal, &header, frame->data) != HAL_OK) {
        ++ch->tx_failed;
        return false;
    }
    return true;
}

HAL_StatusTypeDef CAN_Transmit_Data(FDCAN_HandleTypeDef *hal, uint16_t id,
                                   const uint8_t *data, uint16_t length)
{
    channel_t *ch = from_hal(hal);
    if (!ch || !data || length > 8u || id > 0x7ffu) return HAL_ERROR;
    can_frame_t frame = {.id = id, .len = (uint8_t)length};
    memcpy(frame.data, data, length);
    return can_send((can_bus_t)(ch - channels), &frame) ? HAL_OK : HAL_ERROR;
}

/* 沿用 Pure 的可选示例。调度器不挂接这两个函数，避免在未授权时发帧。 */
__weak void TIM_100us_CAN_PeriodElapsedCallback(void) {}

__weak void TIM_1ms_CAN_PeriodElapsedCallback(void)
{
    const channel_t *bus = &channels[CAN_BUS_1];
    if (!init_finished || !bus->ready || bus->queued || bus->bus_off) return;
    (void)CAN_Transmit_Data(&hfdcan1, 0x1fe, CAN1_0x1fe_Tx_Data, sizeof CAN1_0x1fe_Tx_Data);
}
