/* 自动生成，修改工程根目录的 project_config.json 后请重新生成。 */
#ifndef DM02_APP_CONFIG_H
#define DM02_APP_CONFIG_H
#define APP_CONFIG_VERSION 2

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
#define APP_USE_HWT101CT 0
#define APP_USE_CHASSIS 0
#define APP_USE_BMI088 1
#define APP_USE_W25Q64 1
#define APP_USE_PID 1
#define APP_USE_DJI 1
#define APP_USE_DM 1
#define APP_USE_DM_GROUP 1
#define APP_USE_HT 1
#define APP_USE_DSP 0

/* 位序分别与 can_bus_t、serial_port_t 保持一致。 */
#define APP_CAN_MASK 7u
#define APP_SERIAL_MASK 127u
#define APP_MOTOR_COUNT 3
#define APP_GROUP_COUNT 1
#define APP_DJI_PID 1

/* 用名字访问轴，不依赖配置中的先后顺序。 */
typedef enum {
    AXIS_DJI,
    AXIS_DM,
    AXIS_HT,
    AXIS_COUNT
} motor_axis_t;

#endif
