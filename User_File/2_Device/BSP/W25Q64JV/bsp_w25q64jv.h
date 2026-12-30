#ifndef DM02_BSP_W25Q64JV_H
#define DM02_BSP_W25Q64JV_H
#include "bsp_w25q64.h"

typedef enum {
    W25Q64_ERASE_4K = W25Q64_SECTOR_SIZE,
    W25Q64_ERASE_32K = 32768,
    W25Q64_ERASE_64K = 65536,
    W25Q64_ERASE_CHIP = W25Q64_CAPACITY
} w25q64_erase_t;
typedef enum { W25Q64_IDLE, W25Q64_BUSY, W25Q64_DONE, W25Q64_ERROR } w25q64_state_t;

/* 同一时刻仅一个操作。成功启动后每 1 ms 在前台调用 poll，直至 DONE 或 ERROR。
 * MDMA 接收缓冲由调用方持有至 DONE。写入不跨页。地址必须按擦除大小对齐。
 * 擦除不可逆，整片擦除只接受 address=0。所有写入/擦除均回读验证。 */
bool w25q64_read_start(uint32_t address, uint8_t *dst, size_t length);
bool w25q64_program_start(uint32_t address, const uint8_t *src, size_t length);
bool w25q64_erase_start(uint32_t address, w25q64_erase_t size);
w25q64_state_t w25q64_poll(void);

/* 返回 OCTOSPI2 只读窗口的基址，失败返回 NULL。使用完毕先 unmap 再调用其他接口。 */
const uint8_t *w25q64_map(void);
bool w25q64_unmap(void);
#endif
