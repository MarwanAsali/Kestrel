/* Laptop version of the HAL: readings come from an array and results go to an array. Python
 * calls kestrel_replay through sim/bridge.py. */
#include "hal.h"
#include "app.h"

#define IN_COLUMNS 12 /* gyro x y z valid, accel x y z valid, mag x y z valid */
#define OUT_COLUMNS 8 /* q w x y z, gyro bias x y z, status */

static const float *next_in;
static float *next_out;

void hal_read_sensors(sensor_sample_t *sample)
{
    const float *in = next_in;
    vec3_t gyro = {in[0], in[1], in[2]};
    vec3_t accel = {in[4], in[5], in[6]};
    vec3_t mag = {in[8], in[9], in[10]};
    sample->gyro = gyro;
    sample->gyro_valid = in[3] > 0.5f;
    sample->accel = accel;
    sample->accel_valid = in[7] > 0.5f;
    sample->mag = mag;
    sample->mag_valid = in[11] > 0.5f;
}

void hal_write_attitude(const attitude_output_t *out)
{
    next_out[0] = out->q.w;
    next_out[1] = out->q.x;
    next_out[2] = out->q.y;
    next_out[3] = out->q.z;
    next_out[4] = out->gyro_bias.x;
    next_out[5] = out->gyro_bias.y;
    next_out[6] = out->gyro_bias.z;
    next_out[7] = (float)out->status; /* a small whole number, exact in a float */
}

/* Run the flight software over a whole recording. in has steps x 12 floats, out has room for
 * steps x 8 floats. */
void kestrel_replay(const float *in, float *out, int32_t steps, float declination);

void kestrel_replay(const float *in, float *out, int32_t steps, float declination)
{
    attitude_t att;
    attitude_init(&att, declination);
    for (int32_t i = 0; i < steps; i++) {
        next_in = &in[i * IN_COLUMNS];
        next_out = &out[i * OUT_COLUMNS];
        app_step(&att);
    }
}
