#ifndef DM02_DRV_UART_H
#define DM02_DRV_UART_H

#include "usart.h"
#include "drv_serial.h"

#define UART_BUFFER_SIZE 512u
typedef void (*UART_Callback)(const uint8_t *data, uint16_t length);

typedef struct Struct_UART_Manage_Object {
    UART_HandleTypeDef *UART_Handler;
    UART_Callback Callback_Function;
    uint8_t Rx_Buffer_0[UART_BUFFER_SIZE], Rx_Buffer_1[UART_BUFFER_SIZE];
    uint8_t *Rx_Buffer_Active;
    const uint8_t *Rx_Buffer_Ready;
    uint64_t Rx_Time_Stamp;
    uint16_t position;
    uint8_t tx[SERIAL_TX_MAX];
    bool stream;
} Struct_UART_Manage_Object;

extern Struct_UART_Manage_Object UART1_Manage_Object, UART2_Manage_Object, UART3_Manage_Object;
extern Struct_UART_Manage_Object UART5_Manage_Object, UART7_Manage_Object, UART10_Manage_Object;

UART_HandleTypeDef *UART_Port(serial_port_t port);
bool UART_Init(UART_HandleTypeDef *uart, UART_Callback callback);
bool UART_Reinit(UART_HandleTypeDef *uart);
/* 恢复异常接收，返回配置器选中的 UART 是否都在接收。 */
bool UART_Poll(void);
HAL_StatusTypeDef UART_Transmit_Data(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t length);

#endif
