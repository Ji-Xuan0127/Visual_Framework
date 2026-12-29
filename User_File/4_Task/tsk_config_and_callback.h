#ifndef DM02_TSK_CONFIG_AND_CALLBACK_H
#define DM02_TSK_CONFIG_AND_CALLBACK_H

#include "bsp_bmi088.h"
#include "dvc_sbus.h"

/* 供调试器和上层业务查看。读数有效性由各自标志决定，故障时不使用残留值。 */
typedef struct {
    bool can_ready, serial_ready;
    bool flash_ready, imu_ready, imu_valid, battery_valid;
    bool key_pressed, remote_online;
    float battery_v;
    bmi088_sample_t imu;
    sbus_t remote;
    uint32_t missed_ticks;   /* 主循环超出 1 ms 周期时累计漏掉的节拍 */
} task_status_t;

const task_status_t *Task_Status(void);
void Task_Init(void);
void Task_Loop(void);

#endif
