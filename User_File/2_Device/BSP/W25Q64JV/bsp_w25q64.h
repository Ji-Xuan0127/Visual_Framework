#ifndef DM02_W25Q64_H
#define DM02_W25Q64_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define W25Q64_CAPACITY    (8U * 1024U * 1024U)
#define W25Q64_PAGE_SIZE   256U
#define W25Q64_SECTOR_SIZE 4096U

/* OCTOSPI2 单线间接模式，地址均为芯片内的字节偏移。所有接口仅限主循环串行调用。
 * 擦除、写入会阻塞，避免在电机闭环运行时使用。长数据请分批处理，留出喂狗时间。 */
bool w25q64_init(void);  /* 只检查忙标志与 JEDEC ID，不改配置、不擦写 */
bool w25q64_read(uint32_t address, uint8_t *data, size_t length);

/* 可以跨页，仅支持 1→0。需要 0→1 时由调用方备份并擦除整个扇区。
 * 写入按页回读校验，返回 false 时前面部分页可能已经写入。 */
bool w25q64_program(uint32_t address, const uint8_t *data, size_t length);

/* 不自动向下取整。必须传入 4 KiB 对齐的扇区首地址，原有数据会丢失。 */
bool w25q64_erase_sector(uint32_t address);

#endif
