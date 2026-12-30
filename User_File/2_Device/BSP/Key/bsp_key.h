#ifndef DM02_BSP_KEY_H
#define DM02_BSP_KEY_H
#include <stdbool.h>

typedef enum { BSP_KEY_FREE, BSP_KEY_PRESS, BSP_KEY_RELEASE, BSP_KEY_PRESSED } bsp_key_state_t;
typedef struct {
    bool previous;
    volatile bool sample;
    bsp_key_state_t state;
} bsp_key_t;

/* 每 50 ms 采样，每 1 ms 处理，按下 / 释放边沿仅持续一次处理。 */
void bsp_key_init(bsp_key_t *key);
void bsp_key_read_50ms(bsp_key_t *key);
bsp_key_state_t bsp_key_process_1ms(bsp_key_t *key);

/* 兼容原前台轮询接口，按下与释放均需稳定至少 20 ms。 */
bool board_key_pressed(void);
#endif
