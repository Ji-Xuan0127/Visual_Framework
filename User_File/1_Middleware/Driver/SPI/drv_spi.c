/* dm02_test_pure / drv_spi.cpp。SPI2 DMA，SPI6 为板载 WS2812 阻塞发送。 */
#include "drv_spi.h"
#include "sys_timestamp.h"
#include "tsk_config_and_callback.h"
#include <string.h>

Struct_SPI_Manage_Object SPI2_Manage_Object, SPI6_Manage_Object;

static Struct_SPI_Manage_Object *object(SPI_HandleTypeDef *spi)
{
    if (spi == &hspi2) return &SPI2_Manage_Object;
    if (spi == &hspi6) return &SPI6_Manage_Object;
    return NULL;
}

bool SPI_Init(SPI_HandleTypeDef *spi, SPI_Callback callback)
{
    Struct_SPI_Manage_Object *obj = object(spi);
    if (!obj || obj->busy ||
        (callback && obj->Callback_Function && obj->Callback_Function != callback)) return false;
    obj->SPI_Handler = spi;
    obj->Callback_Function = callback;
    return true;
}

static void finish(SPI_HandleTypeDef *spi, bool ok)
{
    Struct_SPI_Manage_Object *obj = object(spi);
    if (!obj || !obj->busy) return;
    if (obj->Activate_GPIOx) {
        HAL_GPIO_WritePin(obj->Activate_GPIOx, obj->Activate_GPIO_Pin,
                          obj->Activate_Level == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
    if (ok) obj->Rx_Timestamp = timestamp_us();
    obj->busy = false;
    if (ok && init_finished && obj->Callback_Function) {
        obj->Callback_Function(obj->Tx_Buffer, obj->Rx_Buffer,
                               obj->Tx_Buffer_Length, obj->Rx_Buffer_Length);
    }
}

bool SPI_Abort(SPI_HandleTypeDef *spi)
{
    Struct_SPI_Manage_Object *obj = object(spi);
    if (!obj || obj->SPI_Handler != spi) return false;
    if (!obj->busy) return true;
    HAL_StatusTypeDef status = HAL_SPI_Abort(spi);
    finish(spi, false);
    return status == HAL_OK;
}

HAL_StatusTypeDef SPI_Transmit_Receive_Data(SPI_HandleTypeDef *spi, GPIO_TypeDef *port,
                                           uint16_t pin, GPIO_PinState active,
                                           uint16_t tx_len, uint16_t rx_len)
{
    Struct_SPI_Manage_Object *obj = object(spi);
    uint32_t total = (uint32_t)tx_len + rx_len;
    if (!obj || obj->SPI_Handler != spi || !total || total > SPI_BUFFER_SIZE ||
        (spi == &hspi6 && rx_len)) return HAL_ERROR;
    if (obj->busy || HAL_SPI_GetState(spi) != HAL_SPI_STATE_READY) return HAL_BUSY;
    obj->busy = true;
    obj->Activate_GPIOx = port;
    obj->Activate_GPIO_Pin = pin;
    obj->Activate_Level = active;
    obj->Tx_Buffer_Length = tx_len;
    obj->Rx_Buffer_Length = rx_len;
    if (rx_len) memset(obj->Tx_Buffer + tx_len, 0, rx_len);
    if (port) HAL_GPIO_WritePin(port, pin, active);
    HAL_StatusTypeDef result;
    if (spi == &hspi6) {
        result = HAL_SPI_Transmit(spi, obj->Tx_Buffer, tx_len, 3);
        finish(spi, result == HAL_OK);
    } else {
        result = rx_len ? HAL_SPI_TransmitReceive_DMA(spi, obj->Tx_Buffer, obj->Rx_Buffer, (uint16_t)total)
                        : HAL_SPI_Transmit_DMA(spi, obj->Tx_Buffer, tx_len);
        if (result != HAL_OK) finish(spi, false);
    }
    return result;
}

HAL_StatusTypeDef SPI_Transmit_Data(SPI_HandleTypeDef *spi, GPIO_TypeDef *port,
                                   uint16_t pin, GPIO_PinState active, uint16_t count)
{
    return SPI_Transmit_Receive_Data(spi, port, pin, active, count, 0);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *spi)   { finish(spi, true); }
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi) { finish(spi, true); }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi)    { finish(spi, false); }
void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *spi){ finish(spi, false); }
