/* yssickjgd/damiao_mc02_bsp / dm02_test_pure，USTC-RoboWalker。
 * 直接调用时使用双缓冲 ReceiveToIdle。由 Serial 管理的端口使用循环 DMA，
 * 将相同的字节交给接收队列和用户回调，不能各自再启动一组 DMA。 */
#include "drv_uart.h"
#include "app_options.h"
#include "sys_timestamp.h"
#include "tsk_config_and_callback.h"
#include <string.h>

Struct_UART_Manage_Object UART1_Manage_Object, UART2_Manage_Object, UART3_Manage_Object;
Struct_UART_Manage_Object UART5_Manage_Object, UART7_Manage_Object, UART10_Manage_Object;

static const struct {
    UART_HandleTypeDef *uart;
    Struct_UART_Manage_Object *object;
} ports[SERIAL_USB] = {
    [SERIAL_UART1] = { &huart1, &UART1_Manage_Object },
    [SERIAL_UART2] = { &huart2, &UART2_Manage_Object },
    [SERIAL_UART3] = { &huart3, &UART3_Manage_Object },
    [SERIAL_UART5] = { &huart5, &UART5_Manage_Object },
    [SERIAL_UART7] = { &huart7, &UART7_Manage_Object },
    [SERIAL_UART10] = { &huart10, &UART10_Manage_Object }
};

UART_HandleTypeDef *UART_Port(serial_port_t port)
{
    return (unsigned)port < SERIAL_USB ? ports[port].uart : NULL;
}

static serial_port_t lookup(UART_HandleTypeDef *uart)
{
    for (unsigned i = 0; i < SERIAL_USB; ++i) {
        if (ports[i].uart == uart) return (serial_port_t)i;
    }
    return SERIAL_PORT_COUNT;
}

static bool arm(Struct_UART_Manage_Object *obj)
{
    UART_HandleTypeDef *uart = obj->UART_Handler;
    obj->position = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(uart, obj->Rx_Buffer_Active, UART_BUFFER_SIZE) != HAL_OK) {
        return false;
    }
    if (!obj->stream) __HAL_DMA_DISABLE_IT(uart->hdmarx, DMA_IT_HT);
    return true;
}

bool UART_Reinit(UART_HandleTypeDef *uart)
{
    serial_port_t i = lookup(uart);
    if (i >= SERIAL_USB || !uart->hdmarx || ports[i].object->UART_Handler != uart ||
        HAL_UART_AbortReceive(uart) != HAL_OK) return false;
    return arm(ports[i].object);
}

bool UART_Init(UART_HandleTypeDef *uart, UART_Callback callback)
{
    serial_port_t i = lookup(uart);
    if (i >= SERIAL_USB || !uart->hdmarx) return false;
    Struct_UART_Manage_Object *obj = ports[i].object;
    obj->Callback_Function = callback;
    if (obj->UART_Handler) {
        return uart->RxState == HAL_UART_STATE_BUSY_RX || UART_Reinit(uart);
    }
    obj->stream = (APP_SERIAL_MASK & (1u << i)) != 0;
    DMA_HandleTypeDef *dma = uart->hdmarx;
    if (obj->stream) {
        /* FIFO 会使 NDTR 与已写入内存的位置不一致，循环直传保留原有字节流语义。 */
        dma->Init.Mode = DMA_CIRCULAR;
        dma->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(dma) != HAL_OK) return false;
    }
    obj->Rx_Buffer_Active = obj->Rx_Buffer_0;
    obj->UART_Handler = uart;
    return UART_Reinit(uart);
}

bool UART_Poll(void)
{
    bool ready = true;
    for (unsigned i = 0; i < SERIAL_USB; ++i) {
        UART_HandleTypeDef *uart = ports[i].object->UART_Handler;
        if (uart && uart->RxState == HAL_UART_STATE_READY &&
            uart->hdmarx->State != HAL_DMA_STATE_ABORT) {
            (void)UART_Reinit(uart);
        }
        /* 只统计托管的物理串口。USB 未枚举或发送忙都不影响遥控就绪状态。 */
        if ((APP_SERIAL_MASK & (1u << i)) &&
            (!uart || uart->RxState != HAL_UART_STATE_BUSY_RX ||
             uart->hdmarx->State != HAL_DMA_STATE_BUSY)) {
            ready = false;
        }
    }
    return ready;
}

static void publish(serial_port_t i, const uint8_t *data, uint16_t length)
{
    if (!init_finished || !length) return;
    Struct_UART_Manage_Object *obj = ports[i].object;
    obj->Rx_Buffer_Ready = data;
    obj->Rx_Time_Stamp = timestamp_us();
#if APP_USE_SERIAL
    if (obj->stream) serial_rx_isr(i, data, length);
#endif
    if (obj->Callback_Function) obj->Callback_Function(data, length);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    serial_port_t i = lookup(uart);
    if (i >= SERIAL_USB || !ports[i].object->UART_Handler) return;
    Struct_UART_Manage_Object *obj = ports[i].object;
    uint8_t *buf = obj->Rx_Buffer_Active;
    if (!obj->stream) {
        if (HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) return;
        obj->Rx_Buffer_Active = buf == obj->Rx_Buffer_0 ? obj->Rx_Buffer_1 : obj->Rx_Buffer_0;
        (void)arm(obj);
        if (size <= UART_BUFFER_SIZE) publish(i, buf, size);
        return;
    }

    /* DMA 半满、全满和 IDLE 可以同时挂起。用当前位置去重，分两段处理回绕。 */
    uint16_t pos = (UART_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(uart->hdmarx)) % UART_BUFFER_SIZE;
    uint16_t prev = obj->position;
    obj->position = pos;
    if (pos < prev) {
        publish(i, buf + prev, UART_BUFFER_SIZE - prev);
        prev = 0;
    }
    publish(i, buf + prev, pos - prev);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    serial_port_t i = lookup(uart);
    if (i >= SERIAL_USB || !ports[i].object->UART_Handler) return;
#if APP_USE_SERIAL
    if (ports[i].object->stream) serial_rx_error_isr(i);
#endif
    /* Pure 手动模式下没有后台任务。HAL 完成 DMA 异步中止后即可重新挂接。 */
    if (!ports[i].object->stream && uart->RxState == HAL_UART_STATE_READY &&
        uart->hdmarx->State == HAL_DMA_STATE_READY) (void)arm(ports[i].object);
}

HAL_StatusTypeDef UART_Transmit_Data(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t length)
{
    serial_port_t i = lookup(uart);
    if (i >= SERIAL_USB || i == SERIAL_UART5 || !data || !length ||
        length > SERIAL_TX_MAX || !uart->hdmatx) return HAL_ERROR;
    if (uart->gState != HAL_UART_STATE_READY ||
        uart->hdmatx->State != HAL_DMA_STATE_READY) return HAL_BUSY;
    uint8_t *tx = ports[i].object->tx;
    memcpy(tx, data, length);
    return HAL_UART_Transmit_DMA(uart, tx, length);
}
