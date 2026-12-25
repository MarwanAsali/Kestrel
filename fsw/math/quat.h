#ifndef QUAT_H
#define QUAT_H

#include <stdbool.h>

typedef struct {
    float w;
    float x;
    float y;
    float z;
} quat_t;

typedef struct {
    float x;
    float y;
    float z;
} vec3_t;

/* Scales q to length 1. Returns false and leaves q unchanged if it can't. */
bool quat_normalize(quat_t *q);

/* Combines two rotations: b is applied first, then a. */
quat_t quat_multiply(quat_t a, quat_t b);

/* Rotates v from body to NED. q must have length 1. */
vec3_t quat_rotate_vec(quat_t q, vec3_t v);

#endif
