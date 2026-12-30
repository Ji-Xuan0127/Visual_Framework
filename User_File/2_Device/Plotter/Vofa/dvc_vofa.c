/* dm02_test_pure / dvc_vofa · C11 */
#include "dvc_vofa.h"
#include <string.h>
_Static_assert(sizeof(float) == 4, "JustFloat width");

bool vofa_encode(plotter_frame_t *f, uint32_t tail, const float *values, size_t count)
{
    if (!f) return false;
    f->length = 0;
    if (!values || !count || count > PLOTTER_CHANNELS) return false;
    size_t bytes = count * sizeof(float);
    memcpy(f->data, values, bytes);
    memcpy(f->data + bytes, &tail, sizeof tail);
    f->length = (uint16_t)(bytes + sizeof tail);
    return true;
}
