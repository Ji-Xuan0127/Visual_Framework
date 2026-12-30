#ifndef DM02_DVC_SERIALPLOT_H
#define DM02_DVC_SERIALPLOT_H
#include "dvc_plotter.h"
#define SERIALPLOT_HEADER 0xabu
typedef enum {
    SERIALPLOT_U8, SERIALPLOT_U16, SERIALPLOT_U32, SERIALPLOT_I8,
    SERIALPLOT_I16, SERIALPLOT_I32, SERIALPLOT_F32, SERIALPLOT_F64
} serialplot_type_t;
/* values 是同类型的连续数组，最多 24 个分量。校验和不含帧头。 */
bool serialplot_encode(plotter_frame_t *frame, uint8_t header, bool checksum,
                       serialplot_type_t type, const void *values, size_t count);
#endif
