#ifndef DM02_DRV_SPI_H
#define DM02_DRV_SPI_H
#include "spi.h"
#include <stdbool.h>

#define SPI_BUFFER_SIZE 512u

typedef void (*SPI_Callback)(uint8_t *tx, uint8_t *rx, uint16_t tx_len, uint16_t rx_len);
typedef struct Struct_SPI_Manage_Object {
    SPI_HandleTypeDef *SPI_Handler;
    SPI_Callback Callback_Function;
    GPIO_TypeDef *Activate_GPIOx;
    uint16_t Activate_GPIO_Pin;
    GPIO_PinState Activate_Level;
    uint8_t Tx_Buffer[SPI_BUFFER_SIZE], Rx_Buffer[SPI_BUFFER_SIZE];
    uint16_t Tx_Buffer_Length, Rx_Buffer_Length;
    uint64_t Rx_Timestamp;
    volatile bool busy;
} Struct_SPI_Manage_Object;
extern Struct_SPI_Manage_Object SPI2_Manage_Object, SPI6_Manage_Object;

/* 同一 SPI 只能有一个完成回调。原使用者停止传输后传 NULL 释放回调。 */
bool SPI_Init(SPI_HandleTypeDef *spi, SPI_Callback callback);
/* 在前台中止卡住的 DMA，并使当前片选回到非活动电平。 */
bool SPI_Abort(SPI_HandleTypeDef *spi);
HAL_StatusTypeDef SPI_Transmit_Data(SPI_HandleTypeDef *spi, GPIO_TypeDef *port,
                                   uint16_t pin, GPIO_PinState active, uint16_t count);
/* 收发共 tx_len + rx_len 字节。Rx_Buffer 含发送阶段同时收到的字节。 */
HAL_StatusTypeDef SPI_Transmit_Receive_Data(SPI_HandleTypeDef *spi, GPIO_TypeDef *port,
                                           uint16_t pin, GPIO_PinState active,
                                           uint16_t tx_len, uint16_t rx_len);
#endif
