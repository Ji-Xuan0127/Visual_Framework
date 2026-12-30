/* dm02_test_pure / alg_quaternion · C11 */
#include "alg_quaternion.h"
#include "alg_basic.h"
#include <float.h>
#include <string.h>

alg_quat_t alg_quat_conj(alg_quat_t q)
{
    return (alg_quat_t){ q.w, -q.x, -q.y, -q.z };
}

alg_quat_t alg_quat_scale(alg_quat_t q, float scale)
{
    return (alg_quat_t){ q.w*scale, q.x*scale, q.y*scale, q.z*scale };
}

alg_quat_t alg_quat_mul(alg_quat_t a, alg_quat_t b)
{
    return (alg_quat_t){
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}

static float norm2(alg_quat_t q)
{
    return q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
}

bool alg_quat_normalize(alg_quat_t *q)
{
    if (!q) return false;
    float n = norm2(*q);
    if (!isfinite(n) || n < FLT_MIN) return false;
    *q = alg_quat_scale(*q, 1.0f / sqrtf(n));
    return true;
}

bool alg_quat_inverse(alg_quat_t *out, alg_quat_t q)
{
    float n = norm2(q);
    if (!out || !isfinite(n) || n < FLT_MIN) return false;
    *out = alg_quat_scale(alg_quat_conj(q), 1.0f / n);
    return true;
}

bool alg_quat_div(alg_quat_t *out, alg_quat_t a, alg_quat_t b)
{
    alg_quat_t inverse;
    if (!out || !alg_quat_inverse(&inverse, b)) return false;
    alg_quat_t result = alg_quat_mul(a, inverse);
    if (!isfinite(norm2(result))) return false;
    *out = result;
    return true;
}

bool alg_quat_left_matrix(alg_matrix_t *out, alg_quat_t q)
{
    if (!out || !isfinite(norm2(q))) return false;
    *out = ALG_MATRIX(4, 4, q.w, -q.x, -q.y, -q.z,
                            q.x,  q.w, -q.z,  q.y,
                            q.y,  q.z,  q.w, -q.x,
                            q.z, -q.y,  q.x,  q.w);
    return true;
}

bool alg_quat_rotation(alg_matrix_t *out, alg_quat_t q)
{
    if (!out || !alg_quat_normalize(&q)) return false;
    float w = q.w, x = q.x, y = q.y, z = q.z;
    *out = ALG_MATRIX(3, 3,
        1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y),
        2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x),
        2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y));
    return true;
}

bool alg_quat_from_rotation(alg_quat_t *out, const alg_matrix_t *rotation)
{
    if (!out || !alg_mat_valid(rotation) || rotation->rows != 3 || rotation->cols != 3) return false;
    const float *m = rotation->data;
    /* 检查正交性与右手性，拒绝反射矩阵。 */
    float cross[3];
    alg_cross3(cross, m, m+3);
    for (size_t i = 0; i < 3; ++i) {
        const float *r = m + i*3;
        float n = r[0]*r[0] + r[1]*r[1] + r[2]*r[2];
        if (fabsf(n - 1.0f) > 1e-4f || fabsf(cross[i] - m[6+i]) > 1e-4f) return false;
    }

    alg_quat_t q;
    float trace = m[0] + m[4] + m[8];
    if (trace > 0) {
        float s = 2.0f * sqrtf(1 + trace);
        q = (alg_quat_t){0.25f*s, (m[7]-m[5])/s, (m[2]-m[6])/s, (m[3]-m[1])/s};
    } else if (m[0] >= m[4] && m[0] >= m[8]) {
        float s = 2.0f * sqrtf(1 + m[0] - m[4] - m[8]);
        q = (alg_quat_t){(m[7]-m[5])/s, 0.25f*s, (m[1]+m[3])/s, (m[2]+m[6])/s};
    } else if (m[4] >= m[8]) {
        float s = 2.0f * sqrtf(1 + m[4] - m[0] - m[8]);
        q = (alg_quat_t){(m[2]-m[6])/s, (m[1]+m[3])/s, 0.25f*s, (m[5]+m[7])/s};
    } else {
        float s = 2.0f * sqrtf(1 + m[8] - m[0] - m[4]);
        q = (alg_quat_t){(m[3]-m[1])/s, (m[2]+m[6])/s, (m[5]+m[7])/s, 0.25f*s};
    }
    if (!alg_quat_normalize(&q)) return false;
    *out = q;
    return true;
}

alg_quat_t alg_quat_from_euler(float yaw, float pitch, float roll)
{
    float cy = cosf(yaw*0.5f), sy = sinf(yaw*0.5f);
    float cp = cosf(pitch*0.5f), sp = sinf(pitch*0.5f);
    float cr = cosf(roll*0.5f), sr = sinf(roll*0.5f);
    return (alg_quat_t){cy*cp*cr + sy*sp*sr, cy*cp*sr - sy*sp*cr,
                        cy*sp*cr + sy*cp*sr, sy*cp*cr - cy*sp*sr};
}

bool alg_quat_euler(float ypr[3], alg_quat_t q)
{
    if (!ypr || !alg_quat_normalize(&q)) return false;
    float w = q.w, x = q.x, y = q.y, z = q.z;
    ypr[0] = atan2f(2*(w*z+x*y), 1-2*(y*y+z*z));
    ypr[1] = asinf(alg_clamp(2*(w*y-z*x), -1, 1));
    ypr[2] = atan2f(2*(w*x+y*z), 1-2*(x*x+y*y));
    return true;
}

bool alg_quat_from_axis(alg_quat_t *out, const float axis[3], float angle_rad)
{
    if (!out || !axis || !isfinite(angle_rad)) return false;
    float n = hypotf(axis[0], hypotf(axis[1], axis[2]));
    if (!isfinite(n) || n < FLT_MIN) return false;
    float s = sinf(angle_rad * 0.5f) / n;
    *out = (alg_quat_t){ cosf(angle_rad * 0.5f), s*axis[0], s*axis[1], s*axis[2] };
    return true;
}

bool alg_quat_axis(float axis[3], float *angle_rad, alg_quat_t q)
{
    if (!axis || !angle_rad || !alg_quat_normalize(&q)) return false;
    if (q.w < 0) q = alg_quat_scale(q, -1.0f);
    float n = sqrtf(q.x*q.x + q.y*q.y + q.z*q.z);
    *angle_rad = 2.0f * atan2f(n, q.w);
    axis[0] = n > 0 ? q.x/n : 1;
    axis[1] = n > 0 ? q.y/n : 0;
    axis[2] = n > 0 ? q.z/n : 0;
    return true;
}

bool alg_quat_rotate(float out[3], alg_quat_t q, const float v[3])
{
    if (!out || !v || !alg_quat_normalize(&q)) return false;
    alg_quat_t p = {0, v[0], v[1], v[2]};
    alg_quat_t r = alg_quat_mul(alg_quat_mul(q, p), alg_quat_conj(q));
    if (!isfinite(r.x) || !isfinite(r.y) || !isfinite(r.z)) return false;
    out[0] = r.x;
    out[1] = r.y;
    out[2] = r.z;
    return true;
}
