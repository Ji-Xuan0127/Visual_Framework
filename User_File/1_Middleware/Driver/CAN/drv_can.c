#include "drv_can.h"

#include "app_options.h"
#include "fdcan.h"
#include "sys_timestamp.h"
#include <string.h>

#define QUEUE_SIZE 64u

/* 工程使用 CubeH7 1.13.1，DLC 由 HAL 内部移位。换旧版 HAL 时必须同步适配。 */
_Static_assert(FDCAN_DLC_BYTES_8 == 8u, "请检查当前 HAL 的 DLC 编码");

typedef struct {
    FDCAN_HandleTypeDef *hal;
    can_rx_t queue[QUEUE_SIZE];
    volatile uint32_t head;    /* 唯一写入者为该路中断 */
    volatile uint32_t tail;    /* 唯一写入者为主循环 */
    volatile uint32_t dropped;
    volatile bool bus_off;
    uint32_t tx_failed;
    bool ready;
} channel_t;

static channel_t channels[CAN_BUS_COUNT] = {
    [CAN_BUS_1] = { .hal = &hfdcan1 },
    [CAN_BUS_2] = { .hal = &hfdcan2 },
    [CAN_BUS_3] = { .hal = &hfdcan3 }
};

static channel_t *from_hal(FDCAN_HandleTypeDef *hal)
{
    for (unsigned i = 0; i < CAN_BUS_COUNT; ++i) {
        if ((APP_CAN_MASK & (1u << i)) && channels[i].hal == hal) {
            return &channels[i];
        }
    }
    return NULL;
}

static bool start_bus(FDCAN_HandleTypeDef *hal)
{
    /* 标准帧和扩展帧有独立滤波器表，各用编号 0。全零掩码接收所有 ID，
     * 具体电机由任务层按总线、帧类型和 ID 匹配。高擎 S2 必须用扩展帧。 */
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID, .FilterIndex = 0, .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = 0, .FilterID2 = 0
    };
    if (HAL_FDCAN_ConfigFilter(hal, &filter) != HAL_OK) {
        return false;
    }
    filter.IdType = FDCAN_EXTENDED_ID;
    const uint32_t events = FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                            FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF;
    return HAL_FDCAN_ConfigFilter(hal, &filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(hal, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           HAL_FDCAN_Start(hal) == HAL_OK &&
           HAL_FDCAN_ActivateNotification(hal, events, 0) == HAL_OK;
}

bool can_init(void)
{
    bool ok = true;
    for (unsigned i = 0; i < CAN_BUS_COUNT; ++i) {
        /* 保留 CubeMX 初始化，只启动工程勾选的 CAN 通道。 */
        if (!(APP_CAN_MASK & (1u << i))) {
            continue;
        }
        channels[i].ready = start_bus(channels[i].hal);
        ok = ok && channels[i].ready;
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
        FDCAN_RxHeaderTypeDef header;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(hal, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
            ++ch->dropped;
            break;
        }
        uint32_t head = ch->head;
        if (header.RxFrameType != FDCAN_DATA_FRAME || header.FDFormat != FDCAN_CLASSIC_CAN ||
            header.DataLength > 8u || head - ch->tail >= QUEUE_SIZE) {
            ++ch->dropped;
            continue;
        }
        can_rx_t *rx = &ch->queue[head % QUEUE_SIZE];
        rx->received_ms = timestamp_ms();
        rx->frame = (can_frame_t){
            .id = header.Identifier, .extended = header.IdType == FDCAN_EXTENDED_ID,
            .len = (uint8_t)header.DataLength
        };
        memcpy(rx->frame.data, data, rx->frame.len);
        __DMB();
        ch->head = head + 1u;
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
    *stats = (can_stats_t){ch->head, ch->dropped, ch->tx_failed, ch->bus_off};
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
    /* 已关闭自动重发。周期控制每次只送当前目标，总线异常时不积压旧目标。 */
    if (!ch->ready || ch->bus_off || HAL_FDCAN_GetTxFifoFreeLevel(ch->hal) == 0u ||
        HAL_FDCAN_AddMessageToTxFifoQ(ch->hal, &header, frame->data) != HAL_OK) {
        ++ch->tx_failed;
        return false;
    }
    return true;
}
