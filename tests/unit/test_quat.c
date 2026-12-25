/* Tests for fsw/math/quat.c.
 *
 * Expected in fsw/math/quat.h:
 *
 *   typedef struct { float w, x, y, z; } quat_t;    scalar first, body-to-NED
 *   typedef struct { float x, y, z; } vec3_t;       (or include it from vec3.h)
 *
 *   bool   quat_normalize(quat_t *q);
 *       Scale q to unit norm in place and return true. If q has no usable direction (norm
 *       below 1e-6, or any NaN or infinity), return false and leave q unchanged.
 *
 *   quat_t quat_multiply(quat_t a, quat_t b);
 *       Hamilton product a * b. As rotations: b is applied first, then a.
 *
 *   vec3_t quat_rotate_vec(quat_t q, vec3_t v);
 *       Turn v from body axes into NED axes. q must have unit norm.
 *
 * Requirement IDs are TBD until docs/SRS.md has them.
 */
#include <math.h>
#include <stdbool.h>

#include "quat.h"
#include "unity.h"

/* About 8 float rounding steps at 1.0: room for a few operations, not for a wrong formula. */
#define TOL 1e-6f

/* sin and cos of 45 deg, and of 15 deg (half of a 30 deg bank) */
#define S45 0.70710678f
#define S15 0.25881905f
#define C15 0.96592583f

void setUp(void) {}
void tearDown(void) {}

static void check_quat(float w, float x, float y, float z, quat_t q)
{
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOL, w, q.w, "w");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOL, x, q.x, "x");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOL, y, q.y, "y");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOL, z, q.z, "z");
}

static void check_vec(float tol, float x, float y, float z, vec3_t v)
{
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(tol, x, v.x, "x");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(tol, y, v.y, "y");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(tol, z, v.z, "z");
}

/* ---- quat_normalize ---- */

/* N1. |(1, -2, 2, 4)| = sqrt(1 + 4 + 4 + 16) = 5. Signs are kept. @verifies LLR-TBD */
static void test_normalize_scales_to_unit_norm(void)
{
    quat_t q = {1.0f, -2.0f, 2.0f, 4.0f};
    TEST_ASSERT_TRUE(quat_normalize(&q));
    check_quat(0.2f, -0.4f, 0.4f, 0.8f, q);
}

/* N2. A unit quaternion does not change. @verifies LLR-TBD */
static void test_normalize_keeps_unit_quaternion(void)
{
    quat_t q = {1.0f, 0.0f, 0.0f, 0.0f};
    TEST_ASSERT_TRUE(quat_normalize(&q));
    check_quat(1.0f, 0.0f, 0.0f, 0.0f, q);
}

/* N3. Zero has no direction: refuse, do not divide by zero. @verifies LLR-TBD */
static void test_normalize_rejects_zero(void)
{
    quat_t q = {0.0f, 0.0f, 0.0f, 0.0f};
    TEST_ASSERT_FALSE(quat_normalize(&q));
    check_quat(0.0f, 0.0f, 0.0f, 0.0f, q);
}

/* N4. Too small to trust: refuse, and leave the input alone. @verifies LLR-TBD */
static void test_normalize_rejects_tiny(void)
{
    quat_t q = {0.0f, 1e-10f, 0.0f, 0.0f};
    TEST_ASSERT_FALSE(quat_normalize(&q));
    TEST_ASSERT_TRUE(q.w == 0.0f && q.x == 1e-10f && q.y == 0.0f && q.z == 0.0f);
}

/* Put one bad value in each component in turn. The rest is a valid unit quaternion. */
static void check_normalize_rejects_in_each_component(float bad)
{
    quat_t bad_w = {bad, 0.4f, 0.4f, 0.8f};
    quat_t bad_x = {0.2f, bad, 0.4f, 0.8f};
    quat_t bad_y = {0.2f, 0.4f, bad, 0.8f};
    quat_t bad_z = {0.2f, 0.4f, 0.4f, bad};
    TEST_ASSERT_FALSE_MESSAGE(quat_normalize(&bad_w), "bad w");
    TEST_ASSERT_FALSE_MESSAGE(quat_normalize(&bad_x), "bad x");
    TEST_ASSERT_FALSE_MESSAGE(quat_normalize(&bad_y), "bad y");
    TEST_ASSERT_FALSE_MESSAGE(quat_normalize(&bad_z), "bad z");
}

/* N5. NaN or infinity in any one component must not get through as "valid".
 * @verifies LLR-TBD */
static void test_normalize_rejects_nan(void)
{
    check_normalize_rejects_in_each_component(NAN);
}

/* @verifies LLR-TBD */
static void test_normalize_rejects_infinity(void)
{
    check_normalize_rejects_in_each_component(INFINITY);
}

/* ---- quat_multiply ---- */

/* M1. Identity changes nothing, on either side. @verifies LLR-TBD */
static void test_multiply_by_identity(void)
{
    const quat_t one = {1.0f, 0.0f, 0.0f, 0.0f};
    const quat_t q = {0.2f, -0.4f, 0.4f, 0.8f};
    check_quat(0.2f, -0.4f, 0.4f, 0.8f, quat_multiply(one, q));
    check_quat(0.2f, -0.4f, 0.4f, 0.8f, quat_multiply(q, one));
}

/* M2. i*j = k but j*i = -k. Catches swapped arguments and the wrong (JPL) sign convention.
 * @verifies LLR-TBD */
static void test_multiply_order_matters(void)
{
    const quat_t i = {0.0f, 1.0f, 0.0f, 0.0f};
    const quat_t j = {0.0f, 0.0f, 1.0f, 0.0f};
    check_quat(0.0f, 0.0f, 0.0f, 1.0f, quat_multiply(i, j));
    check_quat(0.0f, 0.0f, 0.0f, -1.0f, quat_multiply(j, i));
}

/* M3. All 16 products take part, so one wrong sign anywhere shows up. Worked by hand:
 *   w = 1*5 - 2*6 - 3*7 - 4*8 = -60
 *   x = 1*6 + 2*5 + 3*8 - 4*7 =  12
 *   y = 1*7 - 2*8 + 3*5 + 4*6 =  30
 *   z = 1*8 + 2*7 - 3*6 + 4*5 =  24
 * @verifies LLR-TBD */
static void test_multiply_general_case(void)
{
    const quat_t a = {1.0f, 2.0f, 3.0f, 4.0f};
    const quat_t b = {5.0f, 6.0f, 7.0f, 8.0f};
    check_quat(-60.0f, 12.0f, 30.0f, 24.0f, quat_multiply(a, b));
}

/* ---- quat_rotate_vec: body to NED ---- */

/* R1. No rotation. @verifies LLR-TBD */
static void test_rotate_by_identity(void)
{
    const quat_t q = {1.0f, 0.0f, 0.0f, 0.0f};
    const vec3_t v = {1.0f, -2.0f, 3.0f};
    check_vec(TOL, 1.0f, -2.0f, 3.0f, quat_rotate_vec(q, v));
}

/* R2. Yaw +90 deg (heading east): the nose points east. @verifies LLR-TBD */
static void test_rotate_yaw_90_nose_points_east(void)
{
    const quat_t q = {S45, 0.0f, 0.0f, S45};
    const vec3_t nose = {1.0f, 0.0f, 0.0f};
    check_vec(TOL, 0.0f, 1.0f, 0.0f, quat_rotate_vec(q, nose));
}

/* R3. Pitch +90 deg: the nose points up, which is -z in NED. @verifies LLR-TBD */
static void test_rotate_pitch_90_nose_points_up(void)
{
    const quat_t q = {S45, 0.0f, S45, 0.0f};
    const vec3_t nose = {1.0f, 0.0f, 0.0f};
    check_vec(TOL, 0.0f, 0.0f, -1.0f, quat_rotate_vec(q, nose));
}

/* R4. Roll +90 deg: the right wing points down, +z in NED. @verifies LLR-TBD */
static void test_rotate_roll_90_right_wing_points_down(void)
{
    const quat_t q = {S45, S45, 0.0f, 0.0f};
    const vec3_t right_wing = {0.0f, 1.0f, 0.0f};
    check_vec(TOL, 0.0f, 0.0f, 1.0f, quat_rotate_vec(q, right_wing));
}

/* R5. Held still at 30 deg of right bank, the accelerometer reads
 *   [0, -9.81 sin 30, -9.81 cos 30] = [0, -4.905, -8.4957092]
 * and in NED that is straight up: [0, 0, -9.81]. This is what the EKF will rely on.
 * The tolerance is 10 times larger because the numbers are. @verifies LLR-TBD */
static void test_rotate_accelerometer_at_30_deg_bank(void)
{
    const quat_t q = {C15, S15, 0.0f, 0.0f};
    const vec3_t accel = {0.0f, -4.905f, -8.4957092f};
    check_vec(1e-5f, 0.0f, 0.0f, -9.81f, quat_rotate_vec(q, accel));
}

/* R6. q and -q are the same rotation, so they must give the same result. @verifies LLR-TBD */
static void test_rotate_by_q_and_minus_q_is_the_same(void)
{
    const quat_t q = {0.2f, -0.4f, 0.4f, 0.8f};
    const quat_t minus_q = {-0.2f, 0.4f, -0.4f, -0.8f};
    const vec3_t v = {1.0f, -2.0f, 3.0f};
    const vec3_t expected = quat_rotate_vec(q, v);
    check_vec(TOL, expected.x, expected.y, expected.z, quat_rotate_vec(minus_q, v));
}

/* ---- the functions together ---- */

/* C1. Rotating by a*b is the same as rotating by b, then by a. With a = yaw 90 and
 * b = roll 90: right wing -> down after the roll, and yaw leaves down alone. In the wrong
 * order the answer would be [-1, 0, 0]. @verifies LLR-TBD */
static void test_multiply_and_rotate_agree_on_order(void)
{
    const quat_t yaw = {S45, 0.0f, 0.0f, S45};
    const quat_t roll = {S45, S45, 0.0f, 0.0f};
    const vec3_t right_wing = {0.0f, 1.0f, 0.0f};
    check_vec(TOL, 0.0f, 0.0f, 1.0f, quat_rotate_vec(quat_multiply(yaw, roll), right_wing));
    check_vec(TOL, 0.0f, 0.0f, 1.0f, quat_rotate_vec(yaw, quat_rotate_vec(roll, right_wing)));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normalize_scales_to_unit_norm);
    RUN_TEST(test_normalize_keeps_unit_quaternion);
    RUN_TEST(test_normalize_rejects_zero);
    RUN_TEST(test_normalize_rejects_tiny);
    RUN_TEST(test_normalize_rejects_nan);
    RUN_TEST(test_normalize_rejects_infinity);
    RUN_TEST(test_multiply_by_identity);
    RUN_TEST(test_multiply_order_matters);
    RUN_TEST(test_multiply_general_case);
    RUN_TEST(test_rotate_by_identity);
    RUN_TEST(test_rotate_yaw_90_nose_points_east);
    RUN_TEST(test_rotate_pitch_90_nose_points_up);
    RUN_TEST(test_rotate_roll_90_right_wing_points_down);
    RUN_TEST(test_rotate_accelerometer_at_30_deg_bank);
    RUN_TEST(test_rotate_by_q_and_minus_q_is_the_same);
    RUN_TEST(test_multiply_and_rotate_agree_on_order);
    return UNITY_END();
}
