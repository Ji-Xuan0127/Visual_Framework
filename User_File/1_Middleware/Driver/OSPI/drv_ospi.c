/* dm02_test_pure / drv_ospi.cpp。MC02 的外部 Flash 使用 OCTOSPI2 与 MDMA。 */
#include "drv_ospi.h"
#include "sys_timestamp.h"
#include "tsk_config_and_callback.h"

Struct_OSPI_Manage_Object OSPI2_Manage_Object;

bool OSPI_Init(OSPI_HandleTypeDef *ospi, OSPI_Status_Match_Callback status,
               OSPI_Rx_Callback rx, OSPI_Tx_Callback tx)
{
    if (ospi != &hospi2 || HAL_OSPI_GetState(ospi) != HAL_OSPI_STATE_READY) return false;
    OSPI2_Manage_Object.OSPI_Handler = ospi;
    OSPI2_Manage_Object.Status_Match_Callback_Function = status;
    OSPI2_Manage_Object.Rx_Callback_Function = rx;
    OSPI2_Manage_Object.Tx_Callback_Function = tx;
    return true;
}

static bool registered(OSPI_HandleTypeDef *ospi)
{
    return ospi && ospi == OSPI2_Manage_Object.OSPI_Handler;
}

static bool valid_data(const OSPI_RegularCmdTypeDef *cmd)
{
    return cmd && cmd->DataMode != HAL_OSPI_DATA_NONE && cmd->NbData &&
           cmd->NbData <= OSPI_BUFFER_SIZE;
}

HAL_StatusTypeDef OSPI_Auto_Polling(OSPI_HandleTypeDef *ospi, OSPI_AutoPollingTypeDef *config)
{
    if (!registered(ospi) || !config) return HAL_ERROR;
    return HAL_OSPI_AutoPolling_IT(ospi, config);
}

HAL_StatusTypeDef OSPI_Command(OSPI_HandleTypeDef *ospi, OSPI_RegularCmdTypeDef *cmd)
{
    if (!registered(ospi) || !cmd) return HAL_ERROR;
    if (HAL_OSPI_GetState(ospi) != HAL_OSPI_STATE_READY) return HAL_BUSY;
    return HAL_OSPI_Command(ospi, cmd, 10);
}

static HAL_StatusTypeDef transfer(OSPI_HandleTypeDef *ospi, OSPI_RegularCmdTypeDef *cmd, bool read)
{
    if (!valid_data(cmd) || !registered(ospi) || !ospi->hmdma) return HAL_ERROR;
    HAL_StatusTypeDef result = OSPI_Command(ospi, cmd);
    if (result != HAL_OK) return result;
    result = read ? HAL_OSPI_Receive_DMA(ospi, OSPI2_Manage_Object.Rx_Buffer)
                  : HAL_OSPI_Transmit_DMA(ospi, OSPI2_Manage_Object.Tx_Buffer);
    if (result != HAL_OK) (void)HAL_OSPI_Abort(ospi);
    return result;
}

HAL_StatusTypeDef OSPI_Command_Transmit_Data(OSPI_HandleTypeDef *ospi, OSPI_RegularCmdTypeDef *cmd)
{
    return transfer(ospi, cmd, false);
}

HAL_StatusTypeDef OSPI_Command_Receive_Data(OSPI_HandleTypeDef *ospi, OSPI_RegularCmdTypeDef *cmd)
{
    return transfer(ospi, cmd, true);
}

HAL_StatusTypeDef OSPI_Command_Transmit_Receive_Data(OSPI_HandleTypeDef *ospi,
    OSPI_RegularCmdTypeDef *tx, OSPI_RegularCmdTypeDef *rx)
{
    if (!valid_data(tx) || !valid_data(rx) || !registered(ospi) || !ospi->hmdma) return HAL_ERROR;
    HAL_StatusTypeDef result = OSPI_Command(ospi, tx);
    if (result != HAL_OK) return result;
    result = HAL_OSPI_Transmit(ospi, OSPI2_Manage_Object.Tx_Buffer, 10);
    return result == HAL_OK ? OSPI_Command_Receive_Data(ospi, rx) : result;
}

void HAL_OSPI_StatusMatchCallback(OSPI_HandleTypeDef *ospi)
{
    if (!registered(ospi) || !init_finished) return;
    Struct_OSPI_Manage_Object *obj = &OSPI2_Manage_Object;
    obj->Auto_Polling_Timestamp = timestamp_us();
    if (obj->Status_Match_Callback_Function) obj->Status_Match_Callback_Function();
}

void HAL_OSPI_RxCpltCallback(OSPI_HandleTypeDef *ospi)
{
    if (!registered(ospi) || !init_finished) return;
    Struct_OSPI_Manage_Object *obj = &OSPI2_Manage_Object;
    obj->Rx_Timestamp = timestamp_us();
    if (obj->Rx_Callback_Function) obj->Rx_Callback_Function(obj->Rx_Buffer);
}

void HAL_OSPI_TxCpltCallback(OSPI_HandleTypeDef *ospi)
{
    if (!registered(ospi) || !init_finished) return;
    Struct_OSPI_Manage_Object *obj = &OSPI2_Manage_Object;
    if (obj->Tx_Callback_Function) obj->Tx_Callback_Function(obj->Tx_Buffer);
}

void HAL_OSPI_ErrorCallback(OSPI_HandleTypeDef *ospi)
{
    if (registered(ospi)) ++OSPI2_Manage_Object.error_count;
}
