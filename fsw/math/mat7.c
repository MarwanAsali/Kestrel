#include "mat7.h"
#include <math.h>

void mat7_identity(mat7_t *out)
{
    for (int i = 0; i < MAT7_N; i++) {
        for (int j = 0; j < MAT7_N; j++) {
            out->m[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }
}

void mat7_multiply(const mat7_t *a, const mat7_t *b, mat7_t *out)
{
    for (int i = 0; i < MAT7_N; i++) {
        for (int j = 0; j < MAT7_N; j++) {
            float sum = 0.0f;
            for (int k = 0; k < MAT7_N; k++) {
                sum += a->m[i][k] * b->m[k][j];
            }
            out->m[i][j] = sum;
        }
    }
}

void mat7_multiply_transposed(const mat7_t *a, const mat7_t *b, mat7_t *out)
{
    for (int i = 0; i < MAT7_N; i++) {
        for (int j = 0; j < MAT7_N; j++) {
            float sum = 0.0f;
            for (int k = 0; k < MAT7_N; k++) {
                sum += a->m[i][k] * b->m[j][k];
            }
            out->m[i][j] = sum;
        }
    }
}

void mat7_make_symmetric(mat7_t *a)
{
    for (int i = 0; i < MAT7_N; i++) {
        for (int j = i + 1; j < MAT7_N; j++) {
            float average = 0.5f * (a->m[i][j] + a->m[j][i]);
            a->m[i][j] = average;
            a->m[j][i] = average;
        }
    }
}

bool mat7_is_finite(const mat7_t *a)
{
    for (int i = 0; i < MAT7_N; i++) {
        for (int j = 0; j < MAT7_N; j++) {
            if (!isfinite(a->m[i][j])) {
                return false;
            }
        }
    }
    return true;
}
