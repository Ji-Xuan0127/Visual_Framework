#ifndef DM02_ALG_FSM_H
#define DM02_ALG_FSM_H
#include <stdbool.h>
#include <stdint.h>

/* Pure 退出状态后清零该状态计时，因此只保留当前状态的计时。 */
typedef struct {
    uint8_t count, current;
    uint32_t ticks;
} alg_fsm_t;
bool alg_fsm_init(alg_fsm_t *fsm, uint8_t count, uint8_t initial);
bool alg_fsm_set(alg_fsm_t *fsm, uint8_t state);
void alg_fsm_tick(alg_fsm_t *fsm);
#endif
