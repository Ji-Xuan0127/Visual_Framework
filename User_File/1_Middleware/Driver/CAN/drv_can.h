#ifndef DM02_DRV_CAN_H
#define DM02_DRV_CAN_H

#include "can_frame.h"

/* 枚举顺序对应板上 FDCAN1、2、3。三路均为 1 Mbit/s 经典 CAN。 */
typedef enum { CAN_BUS_1, CAN_BUS_2, CAN_BUS_3, CAN_BUS_COUNT } can_bus_t;

typedef struct {
    can_frame_t frame;
    uint32_t received_ms;  /* TIM5 毫秒时间戳，队列积压时不能用出队时间代替 */
} can_rx_t;

typedef struct {
    uint32_t rx_count;     /* 托管模式为入队帧数，手写模式为已接收帧数 */
    uint32_t rx_dropped;   /* 队列满、格式错误、硬件丢帧事件数 */
    uint32_t tx_failed;    /* 有效发送请求未进入硬件 FIFO 的次数 */
    bool bus_off;          /* 故障锁存，检查接线、波特率和终端电阻后复位开发板 */
} can_stats_t;

/* 在 TIM5 开始计时后初始化。中断只搬运数据，主循环通过 can_read() 取帧。 */
bool can_init(void);
bool can_read(can_bus_t bus, can_rx_t *rx);
bool can_get_stats(can_bus_t bus, can_stats_t *stats);

/* 非阻塞。true 只说明硬件已接收发送请求，不能作为电机已经执行的依据。 */
bool can_send(can_bus_t bus, const can_frame_t *frame);

/* Pure 直接使用这组 HAL 接口。桌面电机协议测试不依赖 STM32 头文件。 */
#if defined(STM32H723xx) || defined(DM02_HAL_TEST)
#include "fdcan.h"
typedef void (*CAN_Callback)(const FDCAN_RxHeaderTypeDef *header, const uint8_t *data);
typedef struct Struct_CAN_Manage_Object {
    FDCAN_HandleTypeDef *CAN_Handler;
    CAN_Callback Callback_Function;
    FDCAN_RxHeaderTypeDef Rx_Header;
    uint8_t Rx_Buffer[64];
    uint64_t Rx_Timestamp;
} Struct_CAN_Manage_Object;
extern Struct_CAN_Manage_Object CAN1_Manage_Object, CAN2_Manage_Object, CAN3_Manage_Object;

/* 与 Pure 手写任务同名的合帧缓冲区。配置器的 motor_tick 使用独立实例表。 */
extern uint8_t CAN1_0x1fe_Tx_Data[8], CAN2_0x1fe_Tx_Data[8], CAN3_0x1fe_Tx_Data[8];
extern uint8_t CAN1_0x1ff_Tx_Data[8], CAN2_0x1ff_Tx_Data[8], CAN3_0x1ff_Tx_Data[8];
extern uint8_t CAN1_0x200_Tx_Data[8], CAN2_0x200_Tx_Data[8], CAN3_0x200_Tx_Data[8];
extern uint8_t CAN1_0x2fe_Tx_Data[8], CAN2_0x2fe_Tx_Data[8], CAN3_0x2fe_Tx_Data[8];
extern uint8_t CAN1_0x2ff_Tx_Data[8], CAN2_0x2ff_Tx_Data[8], CAN3_0x2ff_Tx_Data[8];
extern uint8_t CAN1_0x3fe_Tx_Data[8], CAN2_0x3fe_Tx_Data[8], CAN3_0x3fe_Tx_Data[8];
extern uint8_t CAN1_0x4fe_Tx_Data[8], CAN2_0x4fe_Tx_Data[8], CAN3_0x4fe_Tx_Data[8];
extern uint8_t CAN_Supercap_Tx_Data[8];

/* 均需手动调用。1 ms 示例仅在手写 CAN1 上发送 0x1FE，调用前须检查使能和目标时效。 */
void TIM_100us_CAN_PeriodElapsedCallback(void);
void TIM_1ms_CAN_PeriodElapsedCallback(void);

/* 同一通道多次调用只更新监听函数，不重复启动。回调在中断中运行。 */
bool CAN_Init(FDCAN_HandleTypeDef *can, CAN_Callback callback);
HAL_StatusTypeDef CAN_Transmit_Data(FDCAN_HandleTypeDef *can, uint16_t id,
                                   const uint8_t *data, uint16_t length);
#endif

#endif
