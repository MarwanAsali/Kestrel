#include "quat.h"
#include <math.h>

bool quat_normalize(quat_t *q)
{
    /* length of the quaternion */
    float n = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);

    /* NaN, infinite or almost zero: report failure, leave q alone */
    if (!isfinite(n) || n < 1e-6f) {
        return false;
    }

    q->w = q->w / n;
    q->x = q->x / n;
    q->y = q->y / n;
    q->z = q->z / n;
    return true;
}

quat_t quat_multiply(quat_t a, quat_t b)
{
    quat_t r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}

vec3_t quat_rotate_vec(quat_t q, vec3_t v)
{
    /* t = 2 * (u x v), where u is the x, y, z part of q */
    vec3_t t;
    t.x = 2.0f * (q.y * v.z - q.z * v.y);
    t.y = 2.0f * (q.z * v.x - q.x * v.z);
    t.z = 2.0f * (q.x * v.y - q.y * v.x);

    /* result = v + w * t + (u x t) */
    vec3_t r;
    r.x = v.x + q.w * t.x + (q.y * t.z - q.z * t.y);
    r.y = v.y + q.w * t.y + (q.z * t.x - q.x * t.z);
    r.z = v.z + q.w * t.z + (q.x * t.y - q.y * t.x);
    return r;
}

quat_t quat_from_euler(float roll, float pitch, float heading)
{
    /* One quaternion per axis, each using half its angle, then multiplied together. */
    quat_t about_x = {cosf(0.5f * roll), sinf(0.5f * roll), 0.0f, 0.0f};
    quat_t about_y = {cosf(0.5f * pitch), 0.0f, sinf(0.5f * pitch), 0.0f};
    quat_t about_z = {cosf(0.5f * heading), 0.0f, 0.0f, sinf(0.5f * heading)};
    return quat_multiply(about_z, quat_multiply(about_y, about_x));
}
