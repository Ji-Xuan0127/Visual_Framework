#ifndef DM02_TSK_BACKGROUND_H
#define DM02_TSK_BACKGROUND_H

#include "app_options.h"
#include "bsp_bmi088.h"
#if APP_USE_BMI088
#include "bsp_bmi088_fusion.h"
#endif
#if APP_USE_REMOTE
#include "dvc_remote.h"
#endif
#if APP_USE_HWT101CT
#include "dvc_hwt101ct.h"
#endif
#include "dvc_sbus.h"

/* 供调试器和上层业务查看。读数有效性由各自标志决定，故障时不使用残留值。 */
typedef struct {
    bool can_ready, serial_ready;
    bool flash_ready, imu_ready, imu_valid, battery_valid;
    bool key_pressed, remote_online;
    float battery_v;
    bmi088_sample_t imu;
#if APP_USE_BMI088
    bool imu_dma, attitude_valid;
    bmi088_attitude_t attitude;
#endif
    sbus_t remote;
#if APP_USE_REMOTE
    remote_control_t controller;
#endif
    bool heading_online;
#if APP_USE_HWT101CT
    hwt101ct_t heading;
    float heading_zero_rad;
#endif
    uint32_t missed_ticks;   /* 主循环超出 1 ms 周期时累计漏掉的节拍 */
} task_status_t;

const task_status_t *Task_Status(void);

/* 仅由 Task_Init 和 Task_Loop 调用。ticks_1ms 为 TIM7 累计节拍数。 */
void Task_BackgroundInit(void);
void Task_BackgroundPoll(uint32_t ticks_1ms);

#endif
