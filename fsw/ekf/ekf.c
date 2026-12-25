#include "ekf.h"
#include <math.h>

#define PI_F 3.14159265f

/* Noise values, from the table in docs/SDD.md. */
#define GYRO_NOISE 0.0025f      /* rad/s, each sample */
#define BIAS_DRIFT 1e-5f        /* rad/s per square root of a second */
#define ACCEL_NOISE 0.1f        /* fraction of g */
#define MAG_NOISE 0.104719755f  /* rad, 6 deg of heading */
#define INIT_QUAT_SIGMA 0.02f   /* each component, about 2 deg of attitude */
#define INIT_BIAS_SIGMA 0.0174532925f /* rad/s, 1 deg/s */

/* A magnetic field whose horizontal part is less than this fraction is useless for heading. */
#define MIN_HORIZONTAL_FIELD 0.1f

static float square(float x)
{
    return x * x;
}

void ekf_init(ekf_t *ekf, quat_t q)
{
    ekf->q = q;
    ekf->bias.x = 0.0f;
    ekf->bias.y = 0.0f;
    ekf->bias.z = 0.0f;
    mat7_identity(&ekf->p);
    for (int i = 0; i < MAT7_N; i++) {
        ekf->p.m[i][i] = (i < 4) ? square(INIT_QUAT_SIGMA) : square(INIT_BIAS_SIGMA);
    }
}

bool ekf_predict(ekf_t *ekf, vec3_t gyro, float dt)
{
    const quat_t q = ekf->q;

    /* The small rotation d during this step: half the angle, as quaternions need. */
    vec3_t half = vec3_scale(vec3_sub(gyro, ekf->bias), 0.5f * dt);
    float angle = vec3_norm(half);
    /* sin(angle) / angle tends to 1 for small angles, so never divide by a tiny angle. */
    float ratio = (angle > 1e-6f) ? sinf(angle) / angle : 1.0f;
    quat_t d = {cosf(angle), ratio * half.x, ratio * half.y, ratio * half.z};

    ekf->q = quat_multiply(q, d);
    if (!quat_normalize(&ekf->q)) {
        return false;
    }

    /* F: how a small error now becomes an error after this step.
     * Top left: q * d, written as a matrix times q.
     * Top right: how a bias error turns the attitude the wrong way. Its columns are
     * q * i, q * j and q * k. */
    const float turn[4][4] = {
        {d.w, -d.x, -d.y, -d.z},
        {d.x, d.w, d.z, -d.y},
        {d.y, -d.z, d.w, d.x},
        {d.z, d.y, -d.x, d.w},
    };
    const float axes[4][3] = {
        {-q.x, -q.y, -q.z},
        {q.w, -q.z, q.y},
        {q.z, q.w, -q.x},
        {-q.y, q.x, q.w},
    };
    mat7_t f;
    mat7_identity(&f);
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            f.m[i][j] = turn[i][j];
        }
        for (int j = 0; j < 3; j++) {
            f.m[i][4 + j] = -0.5f * dt * axes[i][j];
        }
    }

    /* P = F P F' + Q */
    mat7_t fp;
    mat7_multiply(&f, &ekf->p, &fp);
    mat7_multiply_transposed(&fp, &f, &ekf->p);

    /* Q: gyro noise enters the attitude the same way as a bias error. */
    float gyro_variance = square(0.5f * dt * GYRO_NOISE);
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            ekf->p.m[i][j] += gyro_variance * (axes[i][0] * axes[j][0] + axes[i][1] * axes[j][1]
                                               + axes[i][2] * axes[j][2]);
        }
    }
    for (int i = 4; i < MAT7_N; i++) {
        ekf->p.m[i][i] += square(BIAS_DRIFT) * dt;
    }

    mat7_make_symmetric(&ekf->p);
    return mat7_is_finite(&ekf->p);
}

/* Kalman update with one measured number.
 *   error    = measured - predicted
 *   slope    = how the prediction changes with q (it never depends directly on the bias)
 *   variance = noise of the measurement, squared
 * One number at a time means dividing by a number, not inverting a matrix. */
static bool update(ekf_t *ekf, const float slope[4], float error, float variance)
{
    float ph[MAT7_N]; /* P H' */
    float s = variance; /* H P H' + R */
    for (int i = 0; i < MAT7_N; i++) {
        ph[i] = 0.0f;
        for (int j = 0; j < 4; j++) {
            ph[i] += ekf->p.m[i][j] * slope[j];
        }
    }
    for (int j = 0; j < 4; j++) {
        s += slope[j] * ph[j];
    }
    if (!isfinite(s) || s < 0.5f * variance) {
        return false; /* s can only be below R if P is no longer a valid covariance */
    }

    float k[MAT7_N]; /* the gain: how far to trust this measurement */
    for (int i = 0; i < MAT7_N; i++) {
        k[i] = ph[i] / s;
    }

    ekf->q.w += k[0] * error;
    ekf->q.x += k[1] * error;
    ekf->q.y += k[2] * error;
    ekf->q.z += k[3] * error;
    ekf->bias.x += k[4] * error;
    ekf->bias.y += k[5] * error;
    ekf->bias.z += k[6] * error;

    /* Joseph form: P = (I - K H) P (I - K H)' + K R K' */
    mat7_t a;
    mat7_t ap;
    mat7_identity(&a);
    for (int i = 0; i < MAT7_N; i++) {
        for (int j = 0; j < 4; j++) {
            a.m[i][j] -= k[i] * slope[j];
        }
    }
    mat7_multiply(&a, &ekf->p, &ap);
    mat7_multiply_transposed(&ap, &a, &ekf->p);
    for (int i = 0; i < MAT7_N; i++) {
        for (int j = 0; j < MAT7_N; j++) {
            ekf->p.m[i][j] += k[i] * variance * k[j];
        }
    }
    mat7_make_symmetric(&ekf->p);

    return quat_normalize(&ekf->q) && vec3_is_finite(ekf->bias) && mat7_is_finite(&ekf->p);
}

float ekf_accel_model(quat_t q, int axis, float slope[4])
{
    /* Straight up is [0, 0, -1] in NED. This is that direction seen from the body. */
    if (axis == 0) {
        slope[0] = 2.0f * q.y;
        slope[1] = -2.0f * q.z;
        slope[2] = 2.0f * q.w;
        slope[3] = -2.0f * q.x;
        return -2.0f * (q.x * q.z - q.w * q.y);
    }
    if (axis == 1) {
        slope[0] = -2.0f * q.x;
        slope[1] = -2.0f * q.w;
        slope[2] = -2.0f * q.z;
        slope[3] = -2.0f * q.y;
        return -2.0f * (q.y * q.z + q.w * q.x);
    }
    slope[0] = 0.0f;
    slope[1] = 4.0f * q.x;
    slope[2] = 4.0f * q.y;
    slope[3] = 0.0f;
    return -(1.0f - 2.0f * (q.x * q.x + q.y * q.y));
}

bool ekf_update_accel(ekf_t *ekf, vec3_t accel)
{
    float size = vec3_norm(accel);
    if (!isfinite(size) || size < 1e-3f) {
        return true; /* no direction to use: skip, the filter itself is fine */
    }
    const float measured[3] = {accel.x / size, accel.y / size, accel.z / size};
    for (int axis = 0; axis < 3; axis++) {
        float slope[4];
        float predicted = ekf_accel_model(ekf->q, axis, slope);
        if (!update(ekf, slope, measured[axis] - predicted, square(ACCEL_NOISE))) {
            return false;
        }
    }
    return true;
}

bool ekf_mag_model(quat_t q, vec3_t mag, float *angle, float slope[4])
{
    float size = vec3_norm(mag);
    if (!isfinite(size) || size < 1e-6f) {
        return false;
    }
    vec3_t m = vec3_scale(mag, 1.0f / size);

    /* The field turned into NED: the first two rows of the rotation matrix times m. */
    float north = (q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z) * m.x
                + 2.0f * (q.x * q.y - q.w * q.z) * m.y + 2.0f * (q.x * q.z + q.w * q.y) * m.z;
    float east = 2.0f * (q.x * q.y + q.w * q.z) * m.x
               + (q.w * q.w - q.x * q.x + q.y * q.y - q.z * q.z) * m.y
               + 2.0f * (q.y * q.z - q.w * q.x) * m.z;
    float horizontal_squared = north * north + east * east;
    if (horizontal_squared < square(MIN_HORIZONTAL_FIELD)) {
        return false;
    }

    /* Slopes of north and east with q. The same four sums appear in both. */
    float a = 2.0f * (q.w * m.x - q.z * m.y + q.y * m.z);
    float b = 2.0f * (q.x * m.x + q.y * m.y + q.z * m.z);
    float c = 2.0f * (-q.y * m.x + q.x * m.y + q.w * m.z);
    float d = 2.0f * (q.z * m.x + q.w * m.y - q.x * m.z);
    const float slope_north[4] = {a, b, c, -d};
    const float slope_east[4] = {d, -c, b, a};

    /* angle = atan2(east, north), so its slope is (N dE - E dN) / (N^2 + E^2) */
    for (int i = 0; i < 4; i++) {
        slope[i] = (north * slope_east[i] - east * slope_north[i]) / horizontal_squared;
    }
    *angle = atan2f(east, north);
    return true;
}

bool ekf_update_mag(ekf_t *ekf, vec3_t mag, float declination)
{
    float angle;
    float slope[4];
    if (!ekf_mag_model(ekf->q, mag, &angle, slope)) {
        return true; /* no heading to use: skip, the filter itself is fine */
    }
    /* Into the range -pi to pi, so that 359 deg against 1 deg counts as 2 deg, not 358. */
    float error = remainderf(declination - angle, 2.0f * PI_F);
    return update(ekf, slope, error, square(MAG_NOISE));
}

float ekf_bias_sigma(const ekf_t *ekf)
{
    float largest = 0.0f;
    for (int i = 4; i < MAT7_N; i++) {
        if (ekf->p.m[i][i] > largest) {
            largest = ekf->p.m[i][i];
        }
    }
    return sqrtf(largest);
}
