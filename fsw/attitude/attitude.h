/* The attitude unit: decides which sensor readings to trust, runs the filter, and says whether
 * the result is valid. Call attitude_step every 10 ms. */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#include "ekf.h"
#include "quat.h"
#include "stuck.h"
#include "vec3.h"

/* One set of readings, body axes, SI units. A "valid" flag is false when there is no new
 * reading in this step. That is normal for the magnetometer in 9 steps out of 10. */
typedef struct {
    vec3_t gyro;  /* rad/s */
    vec3_t accel; /* specific force, m/s^2 */
    vec3_t mag;   /* any unit */
    bool gyro_valid;
    bool accel_valid;
    bool mag_valid;
} sensor_sample_t;

/* Status bits */
#define ATT_VALID 1u       /* the attitude may be used */
#define ATT_GYRO_FAULT 2u  /* gyro missing for too long, or stuck */
#define ATT_ACCEL_STUCK 4u
#define ATT_MAG_STUCK 8u
#define ATT_ACCEL_USED 16u /* the accelerometer corrected the attitude in this step */
#define ATT_MAG_USED 32u   /* the magnetometer corrected the attitude in this step */

/* If ATT_VALID is not set, q is the identity and must not be used. */
typedef struct {
    quat_t q;         /* attitude, body to NED */
    vec3_t gyro_bias; /* rad/s */
    uint32_t status;
} attitude_output_t;

/* Averages collected before the filter can start. */
typedef struct {
    vec3_t accel_sum;
    vec3_t mag_sum;
    uint32_t accel_count;
    uint32_t mag_count;
} startup_t;

typedef struct {
    float declination; /* rad, east positive */
    bool running;      /* false while starting up */
    startup_t startup;
    ekf_t ekf;
    stuck_detector_t gyro_stuck;
    stuck_detector_t accel_stuck;
    stuck_detector_t mag_stuck;
    vec3_t last_gyro;            /* last good reading, used to bridge short gaps */
    uint32_t gyro_missing_count; /* steps in a row without a good reading */
    vec3_t smooth_rate;          /* bias-corrected body rate, smoothed */
} attitude_t;

void attitude_init(attitude_t *att, float declination);

void attitude_step(attitude_t *att, const sensor_sample_t *sample, attitude_output_t *out);

#endif
