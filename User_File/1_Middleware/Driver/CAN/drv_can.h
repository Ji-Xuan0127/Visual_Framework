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
    uint32_t rx_count;     /* 进入软件队列的帧数 */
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

#endif
