#ifndef DM02_APP_OPTIONS_H
#define DM02_APP_OPTIONS_H

/* v2 起角位置使用 rad，角速度使用输出轴 rad/s。拒绝与旧生成物混编。 */
#define DM02_CONFIG_VERSION 2

/* Pure C 底座标记。旧版工程需整体升级 BSP、CubeMX 设置和任务入口。 */
#define DM02_PURE_BSP_VERSION 1

#ifdef DM02_GENERATED
#include "app_config.h"
#if APP_CONFIG_VERSION != DM02_CONFIG_VERSION
#error "Regenerate project_config.json and 3_Generated for rad/s firmware"
#endif
#else
/* 缺少生成文件时仍能从空白 Pure 入口开始手写任务。 */
#define APP_USE_BOARD 1
#define APP_USE_TIMESTAMP 1
#define APP_USE_PURE 1
#define APP_USE_DSP 1
#define APP_USE_ALGORITHMS 1
#define APP_USE_PID 1
#define APP_USE_PLOTTER 1
#define APP_USE_POWERMETER 1
#define APP_USE_CAN 0
#define APP_USE_CAN1 0
#define APP_USE_CAN2 0
#define APP_USE_CAN3 0
#define APP_USE_SERIAL 0
#define APP_USE_UART1 0
#define APP_USE_UART2 0
#define APP_USE_UART3 0
#define APP_USE_UART5 0
#define APP_USE_UART7 0
#define APP_USE_UART10 0
#define APP_USE_USB 0
#define APP_USE_USB_VOFA 0
#define APP_USE_SBUS 0
#define APP_USE_REMOTE 0
#define APP_USE_CHASSIS 0
#define APP_CHASSIS_DEFAULT 0
#define APP_USE_HWT101CT 0
#define APP_USE_W25Q64 0
#define APP_USE_BMI088 0
#define APP_USE_DM 0
#define APP_USE_DM_GROUP 0
#define APP_USE_DJI 0
#define APP_USE_HT 0
#define APP_DJI_PID 0
#define APP_MOTOR_COUNT 0
#define APP_GROUP_COUNT 0
#define APP_CAN_MASK 0u
#define APP_SERIAL_MASK 0u
typedef enum { AXIS_COUNT } motor_axis_t;
#endif

/* 只挂入用户明确选择的应用。单独编译 Pure 库不会启动任何设备任务。 */
#define APP_USE_BACKGROUND (APP_CAN_MASK || APP_SERIAL_MASK || APP_USE_BMI088 || APP_USE_W25Q64 || APP_MOTOR_COUNT)

#endif
