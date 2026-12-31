#include "drv_serial.h"

#include "app_options.h"
#include "drv_uart.h"
#include "drv_usb.h"
#include "usbd_def.h"
#include <string.h>

#define RX_CAPACITY 1024u

/* 单生产者、单消费者。每个端口只由自己的中断写入，主循环读取。
 * 读写计数使用无符号差值，计数器回绕后仍可区分队满和队空。 */
typedef struct {
    volatile uint32_t written;
    volatile uint32_t read;
    volatile uint32_t dropped;
    uint8_t bytes[RX_CAPACITY];
} rx_queue_t;

static rx_queue_t queues[SERIAL_PORT_COUNT];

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

void serial_rx_isr(serial_port_t port, const uint8_t *data, size_t length)
{
    if (enabled(port) && data) enqueue(&queues[port], data, length);
}

void serial_rx_error_isr(serial_port_t port)
{
    /* 硬件错误导致字节流不再连续。与队列溢出一样通知 SBUS 和航向解析器丢弃残帧。 */
    if (enabled(port)) ++queues[port].dropped;
}

bool serial_init(void)
{
    bool ok = true;
    for (unsigned i = 0; i < SERIAL_USB; ++i) {
        if (enabled(i) && !UART_Init(UART_Port(i), NULL)) ok = false;
    }
    return ok;
}

bool serial_poll(void)
{
    return UART_Poll();
}

bool serial_write(serial_port_t port, const uint8_t *data, size_t len)
{
    if (!enabled(port) || !data || !len || len > SERIAL_TX_MAX) return false;
    if (port == SERIAL_USB) return USB_Transmit_Data(data, (uint16_t)len) == USBD_OK;
    return UART_Transmit_Data(UART_Port(port), data, (uint16_t)len) == HAL_OK;
}
