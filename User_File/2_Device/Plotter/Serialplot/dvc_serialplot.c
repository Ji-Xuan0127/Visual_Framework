/* dm02_test_pure / dvc_serialplot · C11 */
#include "dvc_serialplot.h"
#include <string.h>
_Static_assert(sizeof(float) == 4 && sizeof(double) == 8, "Serialplot float width");

bool serialplot_encode(plotter_frame_t *f, uint8_t header, bool checksum,
                       serialplot_type_t type, const void *values, size_t count)
{
    static const uint8_t width[] = {1, 2, 4, 1, 2, 4, 4, 8};
    if (!f) return false;
    f->length = 0;
    if (!values || !count || count > PLOTTER_CHANNELS || (unsigned)type >= sizeof width) return false;
    size_t bytes = count * width[type];
    memcpy(f->data + 1, values, bytes);
    f->data[0] = header;
    if (checksum) {
        uint8_t sum = 0;
        for (size_t i = 1; i <= bytes; ++i) sum += f->data[i];
        f->data[1 + bytes] = sum;
    }
    f->length = (uint16_t)(1 + bytes + checksum);
    return true;
}
