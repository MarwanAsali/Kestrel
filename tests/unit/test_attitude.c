/* Tests for fsw/attitude: start-up, sensor checks and status. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "attitude.h"
#include "unity.h"

static attitude_t att;
static attitude_output_t out;
static uint32_t step_number;

/* A tiny repeating wobble, so that healthy readings are never identical. */
static float wobble(void)
{
    return 1e-4f * (float)(step_number % 7u);
}

/* Level, heading north, not moving. */
static sensor_sample_t level_sample(void)
{
    sensor_sample_t s = {0};
    s.gyro.x = wobble();
    s.accel.x = wobble();
    s.accel.z = -9.81f;
    s.mag.x = 20.0f + wobble();
    s.mag.z = 40.0f;
    s.gyro_valid = true;
    s.accel_valid = true;
    s.mag_valid = (step_number % 10u) == 0u;
    return s;
}

/* Every single step in this file goes through this check of LLR-002. */
static void step(sensor_sample_t s)
{
    attitude_step(&att, &s, &out);
    step_number++;
    float norm = sqrtf(out.q.w * out.q.w + out.q.x * out.q.x + out.q.y * out.q.y
                       + out.q.z * out.q.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, norm); /* fails for NaN too */
    TEST_ASSERT_TRUE(vec3_is_finite(out.gyro_bias));
}

static void run_level(int steps)
{
    for (int i = 0; i < steps; i++) {
        step(level_sample());
    }
}

static bool has(uint32_t bit)
{
    return (out.status & bit) != 0u;
}

void setUp(void)
{
    step_number = 0;
    attitude_init(&att, 0.0f);
}

void tearDown(void) {}

/* @verifies HLR-004 */
static void test_starts_after_one_second(void)
{
    run_level(99);
    TEST_ASSERT_FALSE(has(ATT_VALID));
    run_level(1);
    TEST_ASSERT_TRUE(has(ATT_VALID));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, out.q.w);
}

/* Turning at 5 deg/s: must not start. It starts 1 s after the turn ends. @verifies HLR-004 */
static void test_does_not_start_in_a_turn(void)
{
    for (int i = 0; i < 300; i++) {
        sensor_sample_t s = level_sample();
        s.gyro.z = 0.0873f;
        step(s);
        TEST_ASSERT_FALSE(has(ATT_VALID));
    }
    run_level(100);
    TEST_ASSERT_TRUE(has(ATT_VALID));
}

/* Without a magnetometer there is no heading, so the attitude is not complete.
 * @verifies HLR-004 */
static void test_does_not_start_without_magnetometer(void)
{
    for (int i = 0; i < 300; i++) {
        sensor_sample_t s = level_sample();
        s.mag_valid = false;
        step(s);
        TEST_ASSERT_FALSE(has(ATT_VALID));
    }
}

/* @verifies HLR-005 */
static void test_missing_aiding_sensors_are_skipped(void)
{
    run_level(500);
    for (int i = 0; i < 1000; i++) {
        sensor_sample_t s = level_sample();
        s.accel_valid = false;
        s.mag_valid = false;
        step(s);
        TEST_ASSERT_TRUE(has(ATT_VALID));
        TEST_ASSERT_FALSE(has(ATT_ACCEL_USED) || has(ATT_MAG_USED));
    }
}

/* Flagged at the 10th identical reading, cleared by the first new one. @verifies HLR-006 */
static void test_stuck_accelerometer(void)
{
    run_level(500);
    sensor_sample_t frozen = level_sample();
    frozen.accel.x = 0.123f;
    for (int i = 1; i <= 30; i++) {
        sensor_sample_t s = level_sample();
        s.accel = frozen.accel;
        step(s);
        TEST_ASSERT_EQUAL(i >= 10, has(ATT_ACCEL_STUCK));
        TEST_ASSERT_EQUAL(i < 10, has(ATT_ACCEL_USED));
        TEST_ASSERT_TRUE(has(ATT_VALID));
    }
    run_level(1);
    TEST_ASSERT_FALSE(has(ATT_ACCEL_STUCK));
    TEST_ASSERT_TRUE(has(ATT_ACCEL_USED));
}

/* Flagged at the 5th identical reading. They come every 10 steps, and the flag must also stay
 * on in between. @verifies HLR-006 */
static void test_stuck_magnetometer(void)
{
    run_level(500);
    for (int i = 0; i < 100; i++) {
        sensor_sample_t s = level_sample();
        s.mag.x = 21.0f;
        step(s);
        TEST_ASSERT_EQUAL(i >= 40, has(ATT_MAG_STUCK));
    }
}

/* 5 missing steps are bridged, the 6th makes the attitude invalid. After good data returns it
 * takes 1 s to start again. @verifies HLR-007 */
static void test_missing_gyro(void)
{
    run_level(500);
    for (int i = 1; i <= 20; i++) {
        sensor_sample_t s = level_sample();
        s.gyro_valid = false;
        step(s);
        TEST_ASSERT_EQUAL(i <= 5, has(ATT_VALID));
        TEST_ASSERT_EQUAL(i > 5, has(ATT_GYRO_FAULT));
    }
    run_level(99);
    TEST_ASSERT_FALSE(has(ATT_VALID));
    run_level(1);
    TEST_ASSERT_TRUE(has(ATT_VALID));
}

/* @verifies HLR-007 */
static void test_stuck_gyro(void)
{
    run_level(500);
    for (int i = 1; i <= 20; i++) {
        sensor_sample_t s = level_sample();
        s.gyro.x = 0.01f;
        step(s);
        TEST_ASSERT_EQUAL(i < 10, has(ATT_VALID));
    }
}

/* The accelerometer still reads "level" in a coordinated turn, so it must not be used.
 * @verifies HLR-008 */
static void test_accelerometer_is_ignored_in_a_turn(void)
{
    run_level(3000);
    TEST_ASSERT_TRUE(has(ATT_ACCEL_USED));
    for (int i = 0; i < 300; i++) {
        sensor_sample_t s = level_sample();
        s.gyro.z = 1.5f * 0.0174533f; /* 1.5 deg/s, about 8 deg of bank at 100 kt */
        step(s);
    }
    TEST_ASSERT_FALSE(has(ATT_ACCEL_USED));
}

/* Put NaN, infinities, zero and huge values into each of the 9 inputs in turn, while starting
 * and while running. step() checks every output. Afterwards the unit must work again.
 * @verifies LLR-002 */
static void test_bad_numbers_never_reach_the_output(void)
{
    const float bad[] = {NAN, INFINITY, -INFINITY, 0.0f, 1e30f, -1e38f};
    const int lead_in[] = {50, 500};
    for (int start = 0; start < 2; start++) {
        for (int channel = 0; channel < 9; channel++) {
            for (int b = 0; b < 6; b++) {
                setUp();
                run_level(lead_in[start]);
                for (int i = 0; i < 25; i++) {
                    sensor_sample_t s = level_sample();
                    float *inputs[9] = {&s.gyro.x,  &s.gyro.y,  &s.gyro.z,
                                        &s.accel.x, &s.accel.y, &s.accel.z,
                                        &s.mag.x,   &s.mag.y,   &s.mag.z};
                    *inputs[channel] = bad[b];
                    step(s);
                }
                run_level(250);
                TEST_ASSERT_TRUE(has(ATT_VALID));
            }
        }
    }
}

/* All sensors returning exactly zero, as after a wiring fault. @verifies LLR-002 */
static void test_all_zero_readings(void)
{
    run_level(500);
    for (int i = 0; i < 200; i++) {
        sensor_sample_t s = {0};
        s.gyro_valid = true;
        s.accel_valid = true;
        s.mag_valid = true;
        step(s);
    }
    TEST_ASSERT_FALSE(has(ATT_VALID));
}

/* Damage the filter from the inside: it must notice, say so and restart. @verifies LLR-002 */
static void test_damaged_state_restarts(void)
{
    run_level(500);
    att.ekf.q.w = NAN;
    run_level(1);
    TEST_ASSERT_FALSE(has(ATT_VALID));
    run_level(100);
    TEST_ASSERT_TRUE(has(ATT_VALID));

    att.ekf.p.m[4][4] = INFINITY;
    run_level(1);
    TEST_ASSERT_FALSE(has(ATT_VALID));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_starts_after_one_second);
    RUN_TEST(test_does_not_start_in_a_turn);
    RUN_TEST(test_does_not_start_without_magnetometer);
    RUN_TEST(test_missing_aiding_sensors_are_skipped);
    RUN_TEST(test_stuck_accelerometer);
    RUN_TEST(test_stuck_magnetometer);
    RUN_TEST(test_missing_gyro);
    RUN_TEST(test_stuck_gyro);
    RUN_TEST(test_accelerometer_is_ignored_in_a_turn);
    RUN_TEST(test_bad_numbers_never_reach_the_output);
    RUN_TEST(test_all_zero_readings);
    RUN_TEST(test_damaged_state_restarts);
    return UNITY_END();
}
