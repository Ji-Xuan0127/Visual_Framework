/* dm02_test_pure / alg_fsm · C11 */
#include "alg_fsm.h"
bool alg_fsm_init(alg_fsm_t *fsm, uint8_t count, uint8_t initial)
{
    if (!fsm || initial >= count) return false;
    *fsm = (alg_fsm_t){ .count = count, .current = initial };
    return true;
}

bool alg_fsm_set(alg_fsm_t *fsm, uint8_t state)
{
    if (!fsm || state >= fsm->count) return false;
    fsm->current = state;
    fsm->ticks = 0;
    return true;
}

void alg_fsm_tick(alg_fsm_t *fsm)
{
    if (fsm && fsm->count && fsm->ticks != UINT32_MAX) ++fsm->ticks;
}
