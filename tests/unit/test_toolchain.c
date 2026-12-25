/* Checks that the compiler gives us what the fsw/ rules assume: C99 and 32-bit IEEE floats.
 * It tests the toolchain, not the flight software.
 *
 * @verifies TBD
 */
#include <float.h>
#include <stdint.h>
#include <stdio.h>

static int check(int ok, const char *what)
{
    printf("%s: %s\n", ok ? "PASS" : "FAIL", what);
    return ok ? 0 : 1;
}

int main(void)
{
    int failures = 0;

    failures += check(__STDC_VERSION__ == 199901L, "compiled as C99");
    failures += check(sizeof(float) == sizeof(uint32_t), "float is 32 bits");
    failures += check(FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
                      "float has the IEEE 754 single-precision format");
    failures += check(FLT_EVAL_METHOD == 0, "float arithmetic is not done in extra precision");

    return failures == 0 ? 0 : 1;
}
