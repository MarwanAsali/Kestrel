#ifndef VEC3_H
#define VEC3_H

#include <stdbool.h>

typedef struct {
    float x;
    float y;
    float z;
} vec3_t;

vec3_t vec3_add(vec3_t a, vec3_t b);
vec3_t vec3_sub(vec3_t a, vec3_t b);
vec3_t vec3_scale(vec3_t v, float k);
float vec3_norm(vec3_t v);

/* True if no component is NaN or infinite. */
bool vec3_is_finite(vec3_t v);

#endif
