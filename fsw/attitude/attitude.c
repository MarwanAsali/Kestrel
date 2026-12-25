#include "attitude.h"
#include <math.h>

#define STEP_S 0.01f
#define GRAVITY 9.81f
#define RAD_PER_DEG 0.0174532925f

/* Limits from docs/SDD.md */
#define STARTUP_SAMPLES 100u
#define STARTUP_MIN_MAG_SAMPLES 5u
#define GYRO_MAX_MISSING 5u /* steps, 50 ms */
#define GYRO_STUCK_LIMIT 10u
#define ACCEL_STUCK_LIMIT 10u
#define MAG_STUCK_LIMIT 5u
#define SIZE_LIMIT 0.5f                      /* m/s^2 away from 1 g */
#define TURN_LIMIT_MAX (2.0f * RAD_PER_DEG)  /* rad/s */
#define TURN_LIMIT_BASE (0.5f * RAD_PER_DEG) /* rad/s */
#define TURN_SMOOTHING_S 0.5f

static const vec3_t ZERO = {0.0f, 0.0f, 0.0f};

/* Go back to start-up. The stuck detectors keep running, because a restart does not repair
 * a sensor. */
static void restart(attitude_t *att)
{
    att->running = false;
    att->startup.accel_sum = ZERO;
    att->startup.mag_sum = ZERO;
    att->startup.accel_count = 0;
    att->startup.mag_count = 0;
}

void attitude_init(attitude_t *att, float declination)
{
    att->declination = declination;
    restart(att);
    ekf_init(&att->ekf, quat_from_euler(0.0f, 0.0f, 0.0f));
    stuck_init(&att->gyro_stuck, GYRO_STUCK_LIMIT);
    stuck_init(&att->accel_stuck, ACCEL_STUCK_LIMIT);
    stuck_init(&att->mag_stuck, MAG_STUCK_LIMIT);
    att->last_gyro = ZERO;
    att->gyro_missing_count = 0;
    att->smooth_rate = ZERO;
}

/* True if there is a new reading that can be used. */
static bool check_sensor(stuck_detector_t *detector, vec3_t reading, bool valid)
{
    if (!valid || !vec3_is_finite(reading)) {
        return false;
    }
    stuck_add_reading(detector, reading);
    return !stuck_is_stuck(detector);
}

static bool size_is_one_g(vec3_t accel)
{
    return fabsf(vec3_norm(accel) - GRAVITY) < SIZE_LIMIT;
}

/* Start-up: average level flight for 1 s, then start the filter from that attitude. */
static void run_startup(attitude_t *att, const sensor_sample_t *sample, bool gyro_ok,
                        bool accel_ok, bool mag_ok)
{
    startup_t *s = &att->startup;

    /* The bias is not known yet, so this can only catch a clear turn. */
    bool turning = fabsf(sample->gyro.x) > TURN_LIMIT_MAX || fabsf(sample->gyro.y) > TURN_LIMIT_MAX
                || fabsf(sample->gyro.z) > TURN_LIMIT_MAX;
    if (!gyro_ok || !accel_ok || turning || !size_is_one_g(sample->accel)) {
        restart(att);
        return;
    }

    s->accel_sum = vec3_add(s->accel_sum, sample->accel);
    s->accel_count++;
    if (mag_ok) {
        s->mag_sum = vec3_add(s->mag_sum, sample->mag);
        s->mag_count++;
    }
    if (s->accel_count < STARTUP_SAMPLES) {
        return;
    }
    if (s->mag_count < STARTUP_MIN_MAG_SAMPLES) {
        restart(att);
        return;
    }

    /* Only directions matter below, so the sums do as well as the averages. In level flight
     * the accelerometer reads "up", which gives roll and pitch. */
    vec3_t up = s->accel_sum;
    float roll = atan2f(-up.y, -up.z);
    float pitch = atan2f(up.x, sqrtf(up.y * up.y + up.z * up.z));

    /* Take roll and pitch out of the magnetic field. What is left points to magnetic north. */
    float angle;
    float unused_slope[4];
    if (!ekf_mag_model(quat_from_euler(roll, pitch, 0.0f), s->mag_sum, &angle, unused_slope)) {
        restart(att);
        return;
    }
    ekf_init(&att->ekf, quat_from_euler(roll, pitch, att->declination - angle));
    att->smooth_rate = ZERO;
    att->running = true;
}

/* The accelerometer only shows which way is up when the aircraft is not accelerating. */
static bool accel_can_be_trusted(const attitude_t *att, vec3_t rate, vec3_t accel)
{
    /* Loose while the gyro bias is uncertain, tight once it is known. */
    float limit = TURN_LIMIT_BASE + 3.0f * ekf_bias_sigma(&att->ekf);
    if (limit > TURN_LIMIT_MAX) {
        limit = TURN_LIMIT_MAX;
    }
    return size_is_one_g(accel) && vec3_norm(rate) < TURN_LIMIT_MAX
        && vec3_norm(att->smooth_rate) < limit;
}

/* One normal filter step. Returns the "used" status bits, or sets *broken. */
static uint32_t run_filter(attitude_t *att, const sensor_sample_t *sample, bool accel_ok,
                           bool mag_ok, bool *broken)
{
    uint32_t used = 0;
    *broken = true;

    if (!ekf_predict(&att->ekf, att->last_gyro, STEP_S)) {
        return 0;
    }

    vec3_t rate = vec3_sub(att->last_gyro, att->ekf.bias);
    vec3_t change = vec3_sub(rate, att->smooth_rate);
    att->smooth_rate = vec3_add(att->smooth_rate, vec3_scale(change, STEP_S / TURN_SMOOTHING_S));
    if (!vec3_is_finite(att->smooth_rate)) {
        return 0;
    }

    if (accel_ok && accel_can_be_trusted(att, rate, sample->accel)) {
        if (!ekf_update_accel(&att->ekf, sample->accel)) {
            return 0;
        }
        used |= ATT_ACCEL_USED;
    }
    if (mag_ok) {
        if (!ekf_update_mag(&att->ekf, sample->mag, att->declination)) {
            return 0;
        }
        used |= ATT_MAG_USED;
    }
    *broken = false;
    return used;
}

void attitude_step(attitude_t *att, const sensor_sample_t *sample, attitude_output_t *out)
{
    out->status = 0;

    bool gyro_ok = check_sensor(&att->gyro_stuck, sample->gyro, sample->gyro_valid);
    bool accel_ok = check_sensor(&att->accel_stuck, sample->accel, sample->accel_valid);
    bool mag_ok = check_sensor(&att->mag_stuck, sample->mag, sample->mag_valid);

    if (stuck_is_stuck(&att->accel_stuck)) {
        out->status |= ATT_ACCEL_STUCK;
    }
    if (stuck_is_stuck(&att->mag_stuck)) {
        out->status |= ATT_MAG_STUCK;
    }

    if (gyro_ok) {
        att->last_gyro = sample->gyro;
        att->gyro_missing_count = 0;
    } else if (att->gyro_missing_count <= GYRO_MAX_MISSING) {
        att->gyro_missing_count++; /* stops just above the limit, so it can never overflow */
    }

    if (stuck_is_stuck(&att->gyro_stuck) || att->gyro_missing_count > GYRO_MAX_MISSING) {
        out->status |= ATT_GYRO_FAULT;
        restart(att);
    } else if (!att->running) {
        run_startup(att, sample, gyro_ok, accel_ok, mag_ok);
    } else {
        bool broken;
        out->status |= run_filter(att, sample, accel_ok, mag_ok, &broken);
        if (broken) {
            restart(att);
        }
    }

    if (att->running) {
        out->status |= ATT_VALID;
        out->q = att->ekf.q;
        out->gyro_bias = att->ekf.bias;
    } else {
        out->q = quat_from_euler(0.0f, 0.0f, 0.0f);
        out->gyro_bias = ZERO;
    }
}
