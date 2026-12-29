#ifndef TEST_MOCK_FDCAN_H
#define TEST_MOCK_FDCAN_H

#include <stdint.h>

/* 仅供主机测试。保留 CubeH7 的 ID、DLC 及中断位编码，不模拟实际时序。 */
#define __DMB() ((void)0)
enum {
    FDCAN_STANDARD_ID = 0, FDCAN_EXTENDED_ID = 0x40000000,
    FDCAN_DATA_FRAME = 0, FDCAN_REMOTE_FRAME = 0x20000000,
    FDCAN_CLASSIC_CAN = 0, FDCAN_FD_CAN = 0x00200000,
    FDCAN_DLC_BYTES_8 = 8, FDCAN_ESI_ACTIVE = 0, FDCAN_BRS_OFF = 0,
    FDCAN_NO_TX_EVENTS = 0, FDCAN_FILTER_MASK = 2, FDCAN_FILTER_TO_RXFIFO0 = 1,
    FDCAN_REJECT = 2, FDCAN_REJECT_REMOTE = 1, FDCAN_RX_FIFO0 = 0x40,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE = 1, FDCAN_IT_RX_FIFO0_MESSAGE_LOST = 8,
    FDCAN_IT_BUS_OFF = 1 << 25, FDCAN_PSR_BO = 1 << 7
};

typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t PSR, TXBRP; } FDCAN_GlobalTypeDef;
typedef struct {
    FDCAN_GlobalTypeDef *Instance;
    unsigned filters, started, events;
} FDCAN_HandleTypeDef;
typedef struct {
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, FDFormat;
    uint32_t ErrorStateIndicator, BitRateSwitch, TxEventFifoControl;
} FDCAN_TxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength, FDFormat;
} FDCAN_RxHeaderTypeDef;

extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, const FDCAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t, uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t, FDCAN_RxHeaderTypeDef *, uint8_t *);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, const FDCAN_TxHeaderTypeDef *, const uint8_t *);
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *, uint32_t);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *, uint32_t);
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *, uint32_t);

#endif
