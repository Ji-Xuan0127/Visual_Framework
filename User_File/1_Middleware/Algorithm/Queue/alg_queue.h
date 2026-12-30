#ifndef DM02_ALG_QUEUE_H
#define DM02_ALG_QUEUE_H
#include <stdbool.h>
#include <stddef.h>

/* 存储区由调用者持有，单一执行上下文。队满时拒绝写入，队空时读取返回 false。 */
typedef struct {
    unsigned char *storage;
    size_t size, capacity, front, length;
} alg_queue_t;
bool alg_queue_init(alg_queue_t *q, void *storage, size_t item_size, size_t capacity);
bool alg_queue_push(alg_queue_t *q, const void *item);
bool alg_queue_front(const alg_queue_t *q, void *item);
bool alg_queue_rear(const alg_queue_t *q, void *item);
bool alg_queue_pop(alg_queue_t *q, void *item);
void alg_queue_clear(alg_queue_t *q);
#endif
