#ifndef DM02_DRV_OSPI_H
#define DM02_DRV_OSPI_H

#include "octospi.h"
#include <stdbool.h>

#define OSPI_BUFFER_SIZE 512u
typedef void (*OSPI_Status_Match_Callback)(void);
typedef void (*OSPI_Rx_Callback)(uint8_t *data);
typedef void (*OSPI_Tx_Callback)(uint8_t *data);
typedef struct Struct_OSPI_Manage_Object {
    OSPI_HandleTypeDef *OSPI_Handler;
    OSPI_Status_Match_Callback Status_Match_Callback_Function;
    OSPI_Rx_Callback Rx_Callback_Function;
    OSPI_Tx_Callback Tx_Callback_Function;
    uint8_t Tx_Buffer[OSPI_BUFFER_SIZE], Rx_Buffer[OSPI_BUFFER_SIZE];
    uint64_t Auto_Polling_Timestamp, Rx_Timestamp;
    volatile uint32_t error_count;
} Struct_OSPI_Manage_Object;
extern Struct_OSPI_Manage_Object OSPI2_Manage_Object;

bool OSPI_Init(OSPI_HandleTypeDef *ospi, OSPI_Status_Match_Callback status,
               OSPI_Rx_Callback rx, OSPI_Tx_Callback tx);
HAL_StatusTypeDef OSPI_Auto_Polling(OSPI_HandleTypeDef *ospi, OSPI_AutoPollingTypeDef *config);
HAL_StatusTypeDef OSPI_Command(OSPI_HandleTypeDef *ospi, OSPI_RegularCmdTypeDef *cmd);
HAL_StatusTypeDef OSPI_Command_Transmit_Data(OSPI_HandleTypeDef *ospi, OSPI_RegularCmdTypeDef *cmd);
HAL_StatusTypeDef OSPI_Command_Receive_Data(OSPI_HandleTypeDef *ospi, OSPI_RegularCmdTypeDef *cmd);
/* 分开发送和接收命令，等发送完成后再启动接收 DMA。 */
HAL_StatusTypeDef OSPI_Command_Transmit_Receive_Data(OSPI_HandleTypeDef *ospi,
    OSPI_RegularCmdTypeDef *tx, OSPI_RegularCmdTypeDef *rx);
#endif
