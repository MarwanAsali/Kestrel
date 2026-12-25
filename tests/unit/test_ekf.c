/* Tests for fsw/ekf and the vector and matrix code it uses. */
#include <math.h>
#include <stdbool.h>

#include "ekf.h"
#include "unity.h"

#define RAD_PER_DEG 0.0174532925f

void setUp(void) {}
void tearDown(void) {}

/* Angle between two attitudes, rad. From the vector part, which stays accurate when small. */
static float angle_between(quat_t a, quat_t b)
{
    quat_t conjugate = {a.w, -a.x, -a.y, -a.z};
    quat_t d = quat_multiply(conjugate, b);
    vec3_t v = {d.x, d.y, d.z};
    return 2.0f * atan2f(vec3_norm(v), fabsf(d.w));
}

/* (1, 2, 2) has length 3. @verifies LLR-001 */
static void test_vec3_operations(void)
{
    vec3_t a = {1.0f, 2.0f, 2.0f};
    vec3_t b = {0.5f, -1.0f, 4.0f};
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, vec3_norm(a));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, vec3_add(a, b).x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 4.0f, vec3_scale(a, 2.0f).z);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -3.0f, vec3_sub(b, a).y);
}

/* Row 1 of a is (1, 2, 0...), column 0 of b is (3, 4, 0...): 1*3 + 2*4 = 11. With b
 * transposed, row 0 of b is (3, 5, 0...): 1*3 + 2*5 = 13. @verifies LLR-001 */
static void test_mat7_products(void)
{
    mat7_t a = {0};
    mat7_t b = {0};
    mat7_t out;
    a.m[1][0] = 1.0f;
    a.m[1][1] = 2.0f;
    b.m[0][0] = 3.0f;
    b.m[1][0] = 4.0f;
    b.m[0][1] = 5.0f;
    mat7_multiply(&a, &b, &out);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 11.0f, out.m[1][0]);
    mat7_multiply_transposed(&a, &b, &out);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 13.0f, out.m[1][0]);
}

/* Heading 90 deg alone is (cos 45, 0, 0, sin 45). With roll 90 deg as well, the right wing
 * points down and the nose east. @verifies LLR-001 */
static void test_quat_from_euler(void)
{
    quat_t heading = quat_from_euler(0.0f, 0.0f, 90.0f * RAD_PER_DEG);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.70710678f, heading.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.70710678f, heading.z);

    quat_t q = quat_from_euler(90.0f * RAD_PER_DEG, 0.0f, 90.0f * RAD_PER_DEG);
    vec3_t nose = {1.0f, 0.0f, 0.0f};
    vec3_t right_wing = {0.0f, 1.0f, 0.0f};
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, quat_rotate_vec(q, nose).y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, quat_rotate_vec(q, right_wing).z);
}

/* 10 deg/s about the nose for 9 s is 90 deg of roll. @verifies HLR-001 */
static void test_predict_follows_the_gyro(void)
{
    ekf_t ekf;
    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 0.0f));
    vec3_t gyro = {10.0f * RAD_PER_DEG, 0.0f, 0.0f};
    for (int i = 0; i < 900; i++) {
        TEST_ASSERT_TRUE(ekf_predict(&ekf, gyro, 0.01f));
    }
    quat_t expected = quat_from_euler(90.0f * RAD_PER_DEG, 0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, angle_between(expected, ekf.q));
}

static quat_t nudge(quat_t q, int i, float step)
{
    float *parts[4] = {&q.w, &q.x, &q.y, &q.z};
    *parts[i] += step;
    return q;
}

/* The slopes derived by hand must match slopes measured by nudging q. @verifies HLR-001 */
static void test_accel_model_slope(void)
{
    const quat_t q = quat_from_euler(0.3f, -0.2f, 1.1f);
    const float step = 0.01f;
    for (int axis = 0; axis < 3; axis++) {
        float slope[4];
        float unused[4];
        (void)ekf_accel_model(q, axis, slope);
        for (int i = 0; i < 4; i++) {
            float up = ekf_accel_model(nudge(q, i, step), axis, unused);
            float down = ekf_accel_model(nudge(q, i, -step), axis, unused);
            TEST_ASSERT_FLOAT_WITHIN(1e-3f, (up - down) / (2.0f * step), slope[i]);
        }
    }
}

/* @verifies HLR-002 */
static void test_mag_model_slope(void)
{
    const quat_t q = quat_from_euler(0.3f, -0.2f, 1.1f);
    const vec3_t mag = {12.0f, -20.0f, 40.0f};
    const float step = 0.005f;
    float angle;
    float slope[4];
    float unused[4];
    TEST_ASSERT_TRUE(ekf_mag_model(q, mag, &angle, slope));
    for (int i = 0; i < 4; i++) {
        float up;
        float down;
        TEST_ASSERT_TRUE(ekf_mag_model(nudge(q, i, step), mag, &up, unused));
        TEST_ASSERT_TRUE(ekf_mag_model(nudge(q, i, -step), mag, &down, unused));
        TEST_ASSERT_FLOAT_WITHIN(5e-3f, (up - down) / (2.0f * step), slope[i]);
    }
}

/* Heading east, level, field 20 north and 40 down: the body sees it as [0, -20, 40]. With a
 * declination of 10 deg east the same reading means a heading of 100 deg. Starting 20 deg
 * wrong, the updates must pull the heading there. @verifies HLR-002 */
static void test_mag_update_corrects_heading(void)
{
    const vec3_t mag = {0.0f, -20.0f, 40.0f};
    const float declination = 10.0f * RAD_PER_DEG;
    ekf_t ekf;
    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 80.0f * RAD_PER_DEG));
    const vec3_t still = {0.0f, 0.0f, 0.0f};
    const vec3_t accel = {0.0f, 0.0f, -9.81f};
    for (int i = 0; i < 3000; i++) {
        TEST_ASSERT_TRUE(ekf_predict(&ekf, still, 0.01f));
        TEST_ASSERT_TRUE(ekf_update_accel(&ekf, accel));
        TEST_ASSERT_TRUE(ekf_update_mag(&ekf, mag, declination));
    }
    quat_t expected = quat_from_euler(0.0f, 0.0f, 100.0f * RAD_PER_DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.5f * RAD_PER_DEG, 0.0f, angle_between(expected, ekf.q));
}

/* Aircraft level and still, gyro reading a constant 1 deg/s on every axis: all of it is bias.
 * @verifies HLR-003 */
static void test_bias_is_learned(void)
{
    ekf_t ekf;
    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 0.0f));
    const vec3_t gyro = {RAD_PER_DEG, -RAD_PER_DEG, RAD_PER_DEG};
    const vec3_t accel = {0.0f, 0.0f, -9.81f};
    const vec3_t mag = {20.0f, 0.0f, 40.0f};
    float sigma_at_start = ekf_bias_sigma(&ekf);
    for (int i = 0; i < 6000; i++) {
        TEST_ASSERT_TRUE(ekf_predict(&ekf, gyro, 0.01f));
        TEST_ASSERT_TRUE(ekf_update_accel(&ekf, accel));
        if (i % 10 == 0) {
            TEST_ASSERT_TRUE(ekf_update_mag(&ekf, mag, 0.0f));
        }
    }
    TEST_ASSERT_FLOAT_WITHIN(0.1f * RAD_PER_DEG, gyro.x, ekf.bias.x);
    TEST_ASSERT_FLOAT_WITHIN(0.1f * RAD_PER_DEG, gyro.y, ekf.bias.y);
    TEST_ASSERT_FLOAT_WITHIN(0.1f * RAD_PER_DEG, gyro.z, ekf.bias.z);
    TEST_ASSERT_TRUE(ekf_bias_sigma(&ekf) < 0.1f * sigma_at_start);
}

/* A zero-length quaternion, NaN gyro or damaged covariance must be reported. @verifies LLR-002 */
static void test_broken_filter_is_reported(void)
{
    const vec3_t still = {0.0f, 0.0f, 0.0f};
    const vec3_t bad = {NAN, 0.0f, 0.0f};
    const vec3_t accel = {0.0f, 0.0f, -9.81f};
    ekf_t ekf;

    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 0.0f));
    ekf.q.w = 0.0f;
    TEST_ASSERT_FALSE(ekf_predict(&ekf, still, 0.01f));

    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 0.0f));
    TEST_ASSERT_FALSE(ekf_predict(&ekf, bad, 0.01f));

    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 0.0f));
    ekf.p.m[5][2] = INFINITY;
    TEST_ASSERT_FALSE(ekf_predict(&ekf, still, 0.01f));

    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 0.0f));
    ekf.p.m[1][1] = -1.0f;
    TEST_ASSERT_FALSE(ekf_update_accel(&ekf, accel));
}

/* Readings with no direction are skipped, and change nothing. @verifies LLR-002 */
static void test_useless_readings_are_skipped(void)
{
    const vec3_t zero = {0.0f, 0.0f, 0.0f};
    const vec3_t straight_down = {0.0f, 0.0f, 50.0f};
    const vec3_t huge = {1e30f, 0.0f, 0.0f};
    ekf_t ekf;
    ekf_init(&ekf, quat_from_euler(0.0f, 0.0f, 0.5f));
    const quat_t before = ekf.q;
    TEST_ASSERT_TRUE(ekf_update_accel(&ekf, zero));
    TEST_ASSERT_TRUE(ekf_update_accel(&ekf, huge));
    TEST_ASSERT_TRUE(ekf_update_mag(&ekf, zero, 0.0f));
    TEST_ASSERT_TRUE(ekf_update_mag(&ekf, huge, 0.0f));
    TEST_ASSERT_TRUE(ekf_update_mag(&ekf, straight_down, 0.0f));
    TEST_ASSERT_TRUE(before.w == ekf.q.w && before.z == ekf.q.z);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_vec3_operations);
    RUN_TEST(test_mat7_products);
    RUN_TEST(test_quat_from_euler);
    RUN_TEST(test_predict_follows_the_gyro);
    RUN_TEST(test_accel_model_slope);
    RUN_TEST(test_mag_model_slope);
    RUN_TEST(test_mag_update_corrects_heading);
    RUN_TEST(test_bias_is_learned);
    RUN_TEST(test_broken_filter_is_reported);
    RUN_TEST(test_useless_readings_are_skipped);
    return UNITY_END();
}
