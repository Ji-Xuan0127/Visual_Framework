#include "drv_can.h"
#include "fdcan.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

static FDCAN_GlobalTypeDef regs[3];
FDCAN_HandleTypeDef hfdcan1 = { .Instance = &regs[0] };
FDCAN_HandleTypeDef hfdcan2 = { .Instance = &regs[1] };
FDCAN_HandleTypeDef hfdcan3 = { .Instance = &regs[2] };
static uint32_t now, pending, free_slots = 1, aborted;
static FDCAN_RxHeaderTypeDef incoming;
static can_frame_t sent;
static bool fail_tx, fail_rx;

uint32_t HAL_GetTick(void) { return now; }

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{
    assert(f->FilterIndex == 0 && f->FilterType == FDCAN_FILTER_MASK);
    assert(f->FilterConfig == FDCAN_FILTER_TO_RXFIFO0 && !f->FilterID1 && !f->FilterID2);
    h->filters |= f->IdType == FDCAN_EXTENDED_ID ? 2u : 1u;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t std, uint32_t ext,
                                               uint32_t rstd, uint32_t rext)
{
    assert(h->filters == 3 && std == FDCAN_REJECT && ext == FDCAN_REJECT);
    assert(rstd == FDCAN_REJECT_REMOTE && rext == FDCAN_REJECT_REMOTE);
    h->filters |= 4;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    assert(h->filters == 7);
    h->started = 1;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t events, uint32_t buffers)
{
    assert(h->started && !buffers);
    h->events = events;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo)
{
    assert(h->started && fifo == FDCAN_RX_FIFO0);
    return pending;
}

/* 同一批注入的帧使用连续 ID，首个数据字节也记录 ID，便于检查软件队列顺序。 */
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo,
                                        FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
    assert(h->started && fifo == FDCAN_RX_FIFO0 && pending > 0);
    --pending;
    if (fail_rx) {
        return HAL_ERROR;
    }
    *header = incoming;
    memset(data, (uint8_t)incoming.Identifier++, header->DataLength > 8 ? 64 : header->DataLength);
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h)
{
    assert(h->started);
    return free_slots;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *tx,
                                                const uint8_t *data)
{
    assert(h == &hfdcan1 && free_slots && tx->DataLength <= 8);
    assert(tx->FDFormat == FDCAN_CLASSIC_CAN && tx->TxFrameType == FDCAN_DATA_FRAME);
    assert(tx->BitRateSwitch == FDCAN_BRS_OFF && tx->ErrorStateIndicator == FDCAN_ESI_ACTIVE);
    sent.id = tx->Identifier;
    sent.extended = tx->IdType == FDCAN_EXTENDED_ID;
    sent.len = (uint8_t)tx->DataLength;
    memcpy(sent.data, data, sent.len);
    return fail_tx ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask)
{
    assert(h == &hfdcan2);
    aborted = mask;
    return HAL_OK;
}

static void test_tx(void)
{
    can_frame_t f = { .id = 0x7FF, .len = 8, .data = {1, 2, 3, 4, 5, 6, 7, 8} };
    can_stats_t stats;
    assert(!can_send(CAN_BUS_COUNT, &f) && !can_send(CAN_BUS_1, NULL));
    assert(!can_get_stats((can_bus_t)-1, &stats) && !can_get_stats(CAN_BUS_1, NULL));
    assert(can_send(CAN_BUS_1, &f) && sent.id == f.id && !sent.extended && sent.len == 8);
    assert(!memcmp(f.data, sent.data, 8));
    f.id = 0x800;
    assert(!can_send(CAN_BUS_1, &f));
    f.extended = true;
    f.id = 0x20000000;
    assert(!can_send(CAN_BUS_1, &f));
    f.id = 0x1FFFFFFF;
    f.len = 9;
    assert(!can_send(CAN_BUS_1, &f));
    f.len = 4;
    assert(can_send(CAN_BUS_1, &f) && sent.id == f.id && sent.extended && sent.len == 4);
    free_slots = 0;
    assert(!can_send(CAN_BUS_1, &f));
    free_slots = 1;
    fail_tx = true;
    assert(!can_send(CAN_BUS_1, &f));
    fail_tx = false;
    assert(can_get_stats(CAN_BUS_1, &stats) && stats.tx_failed == 2);
}

static void inject(FDCAN_HandleTypeDef *h, unsigned count)
{
    pending = count;
    HAL_FDCAN_RxFifo0Callback(h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(!pending);
}

static void test_rx(void)
{
    can_rx_t rx;
    can_stats_t stats;
    assert(!can_read(CAN_BUS_COUNT, &rx) && !can_read(CAN_BUS_2, NULL));
    now = UINT32_MAX;
    incoming = (FDCAN_RxHeaderTypeDef){ .Identifier = 0x1234567, .IdType = FDCAN_EXTENDED_ID, .DataLength = 3 };
    inject(&hfdcan2, 1);
    now = 1;
    assert(!can_read(CAN_BUS_1, &rx) && can_read(CAN_BUS_2, &rx));
    assert(rx.frame.extended && rx.frame.id == 0x1234567 && rx.received_ms == UINT32_MAX);
    assert(rx.frame.len == 3 && rx.frame.data[2] == 0x67 && rx.frame.data[3] == 0);

    incoming = (FDCAN_RxHeaderTypeDef){ .RxFrameType = FDCAN_REMOTE_FRAME };
    inject(&hfdcan2, 1);
    incoming = (FDCAN_RxHeaderTypeDef){ .FDFormat = FDCAN_FD_CAN };
    inject(&hfdcan2, 1);
    incoming = (FDCAN_RxHeaderTypeDef){ .DataLength = 15 };
    inject(&hfdcan2, 1);
    fail_rx = true;
    inject(&hfdcan2, 1);
    fail_rx = false;
    HAL_FDCAN_RxFifo0Callback(&hfdcan2, FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
    assert(!can_read(CAN_BUS_2, &rx) && can_get_stats(CAN_BUS_2, &stats));
    assert(stats.rx_count == 1 && stats.rx_dropped == 5);
}

static void test_queue(void)
{
    can_rx_t rx;
    can_stats_t stats;
    incoming = (FDCAN_RxHeaderTypeDef){ .DataLength = 8 };
    for (int i = 0; i < 4; ++i) {
        inject(&hfdcan3, 16);
    }
    inject(&hfdcan3, 1);  /* 第 65 帧丢弃，不能覆盖最早的帧。 */
    for (unsigned id = 0; id <= 80; ++id) {
        if (id == 16) {
            inject(&hfdcan3, 16);  /* 重用刚释放的前 16 个槽位。 */
        }
        if (id != 64) {
            assert(can_read(CAN_BUS_3, &rx));
            assert(!rx.frame.extended && rx.frame.id == id && rx.frame.data[7] == id);
        }
    }
    assert(!can_read(CAN_BUS_3, &rx) && can_get_stats(CAN_BUS_3, &stats));
    assert(stats.rx_count == 80 && stats.rx_dropped == 1);
}

static void test_bus_off(void)
{
    can_stats_t stats;
    can_frame_t f = {0};
    regs[1].TXBRP = 0xA5;
    HAL_FDCAN_ErrorStatusCallback(&hfdcan2, FDCAN_IT_BUS_OFF);
    assert(!aborted && can_get_stats(CAN_BUS_2, &stats) && !stats.bus_off);
    regs[1].PSR = FDCAN_PSR_BO;
    HAL_FDCAN_ErrorStatusCallback(&hfdcan2, FDCAN_IT_BUS_OFF);
    assert(aborted == 0xA5);
    regs[1].PSR = 0;  /* 硬件故障位消失后，软件仍须锁止该路发送。 */
    assert(!can_send(CAN_BUS_2, &f) && can_get_stats(CAN_BUS_2, &stats));
    assert(stats.bus_off && stats.tx_failed == 1 && can_send(CAN_BUS_1, &f));
}

int main(void)
{
    const unsigned events = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF;
    can_stats_t stats;
    assert(!can_get_stats(CAN_BUS_3, &stats));
    assert(!can_send(CAN_BUS_3, &(can_frame_t){ .id = 1 }));
    assert(can_init());
    assert(hfdcan1.events == events && hfdcan2.events == events && hfdcan3.events == events);
    test_tx();
    test_rx();
    test_queue();
    test_bus_off();
    puts("CAN tests passed");
    return 0;
}
