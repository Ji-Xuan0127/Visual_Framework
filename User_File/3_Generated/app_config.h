/* 自动生成，修改工程根目录的 project_config.json 后请重新生成。 */
#ifndef DM02_APP_CONFIG_H
#define DM02_APP_CONFIG_H
#define APP_CONFIG_VERSION 2

#define APP_USE_BOARD 1
#define APP_USE_TIMESTAMP 1
#define APP_USE_PURE 1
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
#define APP_USE_HWT101CT 0
#define APP_USE_CHASSIS 0
#define APP_USE_PLOTTER 1
#define APP_USE_POWERMETER 1
#define APP_USE_BMI088 0
#define APP_USE_W25Q64 0
#define APP_USE_ALGORITHMS 1
#define APP_USE_PID 1
#define APP_USE_DJI 0
#define APP_USE_DM 0
#define APP_USE_DM_GROUP 0
#define APP_USE_HT 0
#define APP_USE_DSP 1
#define APP_CHASSIS_DEFAULT 0

/* 位序分别与 can_bus_t、serial_port_t 保持一致。 */
#define APP_CAN_MASK 0u
#define APP_SERIAL_MASK 0u
#define APP_MOTOR_COUNT 0
#define APP_GROUP_COUNT 0
#define APP_DJI_PID 0

/* 用名字访问轴，不依赖配置中的先后顺序。 */
typedef enum {
    AXIS_COUNT
} motor_axis_t;

#endif
