/* dm02_test_pure / dvc_powermeter · C11 */
#include "dvc_powermeter.h"
#include <math.h>
#include <string.h>
_Static_assert(sizeof(float) == 4, "Powermeter float width");

static bool accept(powermeter_t *m, float current, float voltage, float power, uint32_t now)
{
    if (!isfinite(current) || !isfinite(voltage) || !isfinite(power)) return false;
    m->current_a = current;
    m->voltage_v = voltage;
    m->power_w = power;
    m->last_ms = now;
    m->online = true;
    return true;
}

bool powermeter_feed(powermeter_t *m, uint8_t byte, uint8_t header, bool checksum, uint32_t now)
{
    if (!m || (!m->used && byte != header)) return false;
    m->buffer[m->used++] = byte;
    if (m->used < sizeof m->buffer) return false;
    uint8_t sum = 0;
    for (size_t i = 1; i < 13; ++i) sum += m->buffer[i];
    float data[3];
    memcpy(data, m->buffer + 1, sizeof data);
    if ((!checksum || sum == m->buffer[13]) && accept(m, data[0], data[1], data[2], now)) {
        m->used = 0;
        return true;
    }
    size_t skip = 1;
    while (skip < sizeof m->buffer && m->buffer[skip] != header) ++skip;
    m->used = (uint8_t)(sizeof m->buffer - skip);
    memmove(m->buffer, m->buffer + skip, m->used);
    return false;
}

bool powermeter_can(powermeter_t *m, const uint8_t *data, size_t length, uint32_t now)
{
    if (!m || !data || length != 8) return false;
    float values[2];
    memcpy(values, data, sizeof values);
    return accept(m, values[0], values[1], values[0] * values[1], now);
}

bool powermeter_online(powermeter_t *m, uint32_t now)
{
    if (!m) return false;
    if (m->online && now - m->last_ms >= POWERMETER_TIMEOUT_MS) {
        m->online = false;
        m->current_a = m->voltage_v = m->power_w = 0;
        m->used = 0;
    }
    return m->online;
}
