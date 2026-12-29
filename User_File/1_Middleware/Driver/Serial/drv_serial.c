#include "drv_serial.h"

#include "app_options.h"
#include "usart.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define RX_CAPACITY 1024u
#define DMA_SIZE    256u

/* 单生产者、单消费者。每个端口只由自己的中断写入，主循环读取。
 * 读写计数使用无符号差值，计数器回绕后仍可区分队满和队空。 */
typedef struct {
    volatile uint32_t written;
    volatile uint32_t read;
    volatile uint32_t dropped;
    uint8_t bytes[RX_CAPACITY];
} rx_queue_t;

static rx_queue_t queues[SERIAL_PORT_COUNT];
static UART_HandleTypeDef *const uarts[SERIAL_USB] = {
    [SERIAL_UART1] = &huart1, [SERIAL_UART2] = &huart2, [SERIAL_UART3] = &huart3,
    [SERIAL_UART5] = &huart5, [SERIAL_UART7] = &huart7, [SERIAL_UART10] = &huart10
};

/* DMA1/2 缓冲区位于 RAM_D1，当前工程只开 I-Cache。若启用 D-Cache，
 * 应将这两块缓冲区放入 MPU 非缓存区或按缓存行做一致性维护。 */
static uint8_t dma_rx[SERIAL_USB][DMA_SIZE];
static uint8_t dma_tx[SERIAL_USB][SERIAL_TX_MAX];
static uint32_t rx_pos[SERIAL_USB];

/* 未选中的串口不启动 DMA，也不能被异常恢复逻辑重新拉起。 */
static bool enabled(unsigned port)
{
    return port < SERIAL_PORT_COUNT && (APP_SERIAL_MASK & (1u << port)) != 0u;
}

static void enqueue(rx_queue_t *queue, const uint8_t *data, size_t len)
{
    const uint32_t start = queue->written;
    const uint32_t free_space = RX_CAPACITY - (start - queue->read);
    if (len > free_space) {
        queue->dropped += len - free_space;
        len = free_space;
    }
    for (size_t i = 0; i < len; ++i) {
        queue->bytes[(start + i) % RX_CAPACITY] = data[i];
    }
    __DMB();  /* 先写入数据，再向主循环发布写指针。 */
    queue->written = start + len;
}

size_t serial_read(serial_port_t port, uint8_t *out, size_t capacity)
{
    if (!enabled(port) || out == NULL) {
        return 0;
    }
    rx_queue_t *queue = &queues[port];
    const uint32_t start = queue->read;
    size_t len = queue->written - start;
    __DMB();
    if (len > capacity) {
        len = capacity;
    }
    for (size_t i = 0; i < len; ++i) {
        out[i] = queue->bytes[(start + i) % RX_CAPACITY];
    }
    __DMB();  /* 读完才能让中断复用这段空间。 */
    queue->read = start + len;
    return len;
}

void serial_discard_rx(serial_port_t port)
{
    if ((unsigned)port < SERIAL_PORT_COUNT) {
        queues[port].read = queues[port].written;
    }
}

uint32_t serial_rx_dropped(serial_port_t port)
{
    return (unsigned)port < SERIAL_PORT_COUNT ? queues[port].dropped : 0;
}

static bool start_rx(unsigned i)
{
    UART_HandleTypeDef *uart = uarts[i];
    /* 清除线路错误和滞留字节。只复位接收方向，保留在途发送。 */
    if (uart->hdmarx == NULL || HAL_UART_AbortReceive(uart) != HAL_OK) {
        return false;
    }
    rx_pos[i] = 0;
    return HAL_UARTEx_ReceiveToIdle_DMA(uart, dma_rx[i], DMA_SIZE) == HAL_OK;
}

bool serial_init(void)
{
    bool ok = true;
    for (unsigned i = 0; i < SERIAL_USB; ++i) {
        if (enabled(i) && !start_rx(i)) {
            ok = false;
        }
    }
    return ok;
}

void serial_poll(void)
{
    /* 循环 DMA 正常时持续 BUSY_RX。串口错误后 HAL 先结束接收，再异步中止
     * DMA，等待中止结束后在主循环重启，避免在中断里阻塞或重复启动。 */
    for (unsigned i = 0; i < SERIAL_USB; ++i) {
        if (!enabled(i)) {
            continue;
        }
        UART_HandleTypeDef *uart = uarts[i];
        if (uart->RxState == HAL_UART_STATE_READY && uart->hdmarx != NULL &&
            uart->hdmarx->State != HAL_DMA_STATE_ABORT) {
            (void)start_rx(i);
        }
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    /* IDLE、半满和全满可能同时挂起。每次读取 DMA 当前写入位置，
     * 避免按过期的 size 重复入队。RX DMA 使用循环直传，不经过 DMA FIFO。 */
    (void)size;
    for (unsigned i = 0; i < SERIAL_USB; ++i) {
        if (!enabled(i) || uart != uarts[i]) {
            continue;
        }
        const uint32_t pos = (DMA_SIZE - __HAL_DMA_GET_COUNTER(uart->hdmarx)) % DMA_SIZE;
        uint32_t old = rx_pos[i];
        if (pos < old) {
            enqueue(&queues[i], &dma_rx[i][old], DMA_SIZE - old);
            old = 0;
        }
        enqueue(&queues[i], &dma_rx[i][old], pos - old);
        rx_pos[i] = pos;
        return;
    }
}

void serial_usb_rx_isr(const uint8_t *data, uint32_t len)
{
    if (enabled(SERIAL_USB)) {
        enqueue(&queues[SERIAL_USB], data, len);
    }
}

bool serial_write(serial_port_t port, const uint8_t *data, size_t len)
{
    if (!enabled(port) || port == SERIAL_UART5 ||
        data == NULL || len == 0 || len > SERIAL_TX_MAX) {
        return false;
    }
    if (port == SERIAL_USB) {
        /* CubeMX 的原型没有 const，CDC_Transmit_HS 内部只读并复制数据。 */
        return CDC_Transmit_HS((uint8_t *)data, (uint16_t)len) == USBD_OK;
    }
    UART_HandleTypeDef *uart = uarts[port];
    if (uart->gState != HAL_UART_STATE_READY || uart->hdmatx == NULL ||
        uart->hdmatx->State != HAL_DMA_STATE_READY) {
        return false;
    }
    memcpy(dma_tx[port], data, len);
    return HAL_UART_Transmit_DMA(uart, dma_tx[port], (uint16_t)len) == HAL_OK;
}
