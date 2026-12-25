/* The 7-state extended Kalman filter: the maths only. What to do with bad sensors, and when
 * to skip an update, is decided in fsw/attitude. The design is explained in docs/SDD.md. */
#ifndef EKF_H
#define EKF_H

#include <stdbool.h>

#include "mat7.h"
#include "quat.h"
#include "vec3.h"

typedef struct {
    quat_t q;    /* attitude, body to NED (states 0 to 3) */
    vec3_t bias; /* gyro bias, rad/s (states 4 to 6) */
    mat7_t p;    /* covariance: how uncertain the states are */
} ekf_t;

/* Start from a known attitude, with zero bias. */
void ekf_init(ekf_t *ekf, quat_t q);

/* The three functions below return false if the filter has broken down numerically. The caller
 * must then treat the attitude as invalid and start again. */

/* Move the attitude forward by dt seconds using the gyro reading (rad/s). */
bool ekf_predict(ekf_t *ekf, vec3_t gyro, float dt);

/* Correct roll and pitch from the accelerometer reading (specific force, m/s^2). */
bool ekf_update_accel(ekf_t *ekf, vec3_t accel);

/* Correct heading from the magnetometer reading (any unit). declination is the angle from true
 * north to magnetic north in rad, east positive. */
bool ekf_update_mag(ekf_t *ekf, vec3_t mag, float declination);

/* Uncertainty (one sigma) of the least certain gyro bias, rad/s. */
float ekf_bias_sigma(const ekf_t *ekf);

/* Predicted sensor values and their slopes. Only public so that the unit tests can compare the
 * slopes with numerical differences. */

/* Predicted accelerometer direction along one body axis (0, 1, 2), and its slope with q. */
float ekf_accel_model(quat_t q, int axis, float slope[4]);

/* Direction of the measured field in the horizontal plane, rad from true north, and its slope
 * with q. Returns false if the field is too close to vertical to give a heading. */
bool ekf_mag_model(quat_t q, vec3_t mag, float *angle, float slope[4]);

#endif
