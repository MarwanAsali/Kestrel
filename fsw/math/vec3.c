#include "vec3.h"
#include <math.h>

vec3_t vec3_add(vec3_t a, vec3_t b)
{
    vec3_t r = {a.x + b.x, a.y + b.y, a.z + b.z};
    return r;
}

vec3_t vec3_sub(vec3_t a, vec3_t b)
{
    vec3_t r = {a.x - b.x, a.y - b.y, a.z - b.z};
    return r;
}

vec3_t vec3_scale(vec3_t v, float k)
{
    vec3_t r = {k * v.x, k * v.y, k * v.z};
    return r;
}

float vec3_norm(vec3_t v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

bool vec3_is_finite(vec3_t v)
{
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}
