#ifndef DM02_SERIAL_H
#define DM02_SERIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SERIAL_TX_MAX 256u

typedef enum {
    SERIAL_UART1,  /* USART1、UART7、USART10 为 115200 8N1 */
    SERIAL_UART2,  /* USART2、USART3 为 RS485，1 Mbps，硬件自动切换 DE */
    SERIAL_UART3,
    SERIAL_UART5,  /* SBUS，100000 8E2，只接收 */
    SERIAL_UART7,
    SERIAL_UART10,
    SERIAL_USB,    /* USB CDC 虚拟串口 */
    SERIAL_PORT_COUNT
} serial_port_t;

/* 在 CubeMX 初始化 DMA、串口、USB 后调用一次。主循环调用 poll 恢复异常接收。 */
bool serial_init(void);
bool serial_poll(void); /* 恢复后返回全部受管 UART 的接收状态，与 USB 连接无关 */

/* 仅供主循环调用。按字节流读取，不保证一次读出一帧，返回实际字节数。
 * 每路可缓存 1024 字节，溢出时丢弃新数据。可用 dropped 观察累计丢弃的字节数。 */
size_t serial_read(serial_port_t port, uint8_t *out, size_t capacity);
void serial_discard_rx(serial_port_t port); /* 丢弃调用时已入队的数据，不中断 DMA */
uint32_t serial_rx_dropped(serial_port_t port);

/* 仅供主循环调用。成功表示已复制并提交异步发送，调用方可立即复用 data。
 * 忙、未枚举、只读端口或长度不在 1~SERIAL_TX_MAX 时返回 false，不排队。 */
bool serial_write(serial_port_t port, const uint8_t *data, size_t len);

/* 仅供统一 UART / USB 接收回调使用。 */
void serial_rx_isr(serial_port_t port, const uint8_t *data, size_t length);
void serial_rx_error_isr(serial_port_t port);

#endif
