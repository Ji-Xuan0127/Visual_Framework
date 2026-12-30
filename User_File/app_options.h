#ifndef DM02_APP_OPTIONS_H
#define DM02_APP_OPTIONS_H

/* v2 起角位置使用 rad，角速度使用输出轴 rad/s。拒绝与旧生成物混编。 */
#define DM02_CONFIG_VERSION 2

/* 配置器负责生成 app_config.h。未生成时仍能单独构建原有三轴示例。 */
#ifdef DM02_GENERATED
#include "app_config.h"
#if APP_CONFIG_VERSION != DM02_CONFIG_VERSION
#error "Regenerate project_config.json and 3_Generated for rad/s firmware"
#endif
#else
#define APP_USE_BOARD 1
#define APP_USE_TIMESTAMP 1
#define APP_USE_CAN 1
#define APP_USE_CAN1 1
#define APP_USE_CAN2 1
#define APP_USE_CAN3 1
#define APP_USE_SERIAL 1
#define APP_USE_UART1 1
#define APP_USE_UART2 1
#define APP_USE_UART3 1
#define APP_USE_UART5 1
#define APP_USE_UART7 1
#define APP_USE_UART10 1
#define APP_USE_USB 1
#define APP_USE_SBUS 1
#define APP_USE_REMOTE 0
#define APP_USE_CHASSIS 0
#define APP_USE_HWT101CT 0
#define APP_USE_W25Q64 1
#define APP_USE_BMI088 1
#define APP_USE_PID 1
#define APP_USE_DSP 0
#define APP_USE_DM 1
#define APP_USE_DM_GROUP 1
#define APP_USE_DJI 1
#define APP_USE_HT 1
#define APP_DJI_PID 1
#define APP_MOTOR_COUNT 3
#define APP_GROUP_COUNT 1
#define APP_CAN_MASK 7u
#define APP_SERIAL_MASK 127u
typedef enum { AXIS_DJI, AXIS_DM, AXIS_HT, AXIS_COUNT } motor_axis_t;
#endif

#endif
