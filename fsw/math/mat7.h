#ifndef MAT7_H
#define MAT7_H

#include <stdbool.h>

#define MAT7_N 7

/* 7x7 matrix, m[row][column]. In a struct so that it can be copied and passed as const. */
typedef struct {
    float m[MAT7_N][MAT7_N];
} mat7_t;

/* out = identity */
void mat7_identity(mat7_t *out);

/* out = a * b. out must not be a or b. */
void mat7_multiply(const mat7_t *a, const mat7_t *b, mat7_t *out);

/* out = a * transpose(b). out must not be a or b. */
void mat7_multiply_transposed(const mat7_t *a, const mat7_t *b, mat7_t *out);

/* Average each pair m[i][j], m[j][i], which rounding slowly pulls apart. */
void mat7_make_symmetric(mat7_t *a);

/* True if no element is NaN or infinite. */
bool mat7_is_finite(const mat7_t *a);

#endif
