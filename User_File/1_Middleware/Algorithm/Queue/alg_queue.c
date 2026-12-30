/* dm02_test_pure / alg_queue · C11 */
#include "alg_queue.h"
#include <stdint.h>
#include <string.h>

bool alg_queue_init(alg_queue_t *q, void *storage, size_t size, size_t capacity)
{
    if (!q || !storage || !size || !capacity || capacity > SIZE_MAX / size) return false;
    *q = (alg_queue_t){ .storage = storage, .size = size, .capacity = capacity };
    return true;
}

static unsigned char *position(const alg_queue_t *q, size_t offset)
{
    size_t left = q->capacity - q->front;
    size_t index = offset < left ? q->front + offset : offset - left;
    return q->storage + index * q->size;
}

bool alg_queue_push(alg_queue_t *q, const void *item)
{
    if (!q || !item || q->length >= q->capacity) return false;
    memmove(position(q, q->length), item, q->size);
    ++q->length;
    return true;
}

bool alg_queue_front(const alg_queue_t *q, void *item)
{
    if (!q || !item || !q->length) return false;
    memmove(item, position(q, 0), q->size);
    return true;
}

bool alg_queue_rear(const alg_queue_t *q, void *item)
{
    if (!q || !item || !q->length) return false;
    memmove(item, position(q, q->length - 1), q->size);
    return true;
}

bool alg_queue_pop(alg_queue_t *q, void *item)
{
    if (!alg_queue_front(q, item)) return false;
    if (++q->front == q->capacity) q->front = 0;
    --q->length;
    return true;
}

void alg_queue_clear(alg_queue_t *q)
{
    if (q) q->front = q->length = 0;
}
