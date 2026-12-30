#ifndef DM02_DVC_VOFA_H
#define DM02_DVC_VOFA_H
#include "dvc_plotter.h"
#define VOFA_TAIL 0x7f800000u
/* VOFA+ JustFloat，默认尾标志为 00 00 80 7F。 */
bool vofa_encode(plotter_frame_t *frame, uint32_t tail, const float *values, size_t count);
#endif
