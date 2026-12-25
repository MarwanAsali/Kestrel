/* Checks that the compiler gives us what the fsw/ rules assume. That the code builds with no
 * warnings and runs with no sanitizer reports is enforced by the build flags: either one
 * stops the build or fails the test run. */
#include <float.h>
#include <stdint.h>

#include "unity.h"

void setUp(void) {}
void tearDown(void) {}

/* @verifies LLR-003 */
static void test_compiled_as_c99(void)
{
    TEST_ASSERT_TRUE(__STDC_VERSION__ == 199901L);
}

/* @verifies LLR-003 */
static void test_float_is_32_bit_ieee(void)
{
    TEST_ASSERT_EQUAL_UINT(sizeof(uint32_t), sizeof(float));
    TEST_ASSERT_TRUE(FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128);
    TEST_ASSERT_TRUE_MESSAGE(FLT_EVAL_METHOD == 0, "float maths uses extra precision");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_compiled_as_c99);
    RUN_TEST(test_float_is_32_bit_ieee);
    return UNITY_END();
}
