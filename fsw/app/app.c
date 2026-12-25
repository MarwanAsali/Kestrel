#include "app.h"
#include "hal.h"

void app_step(attitude_t *att)
{
    sensor_sample_t sample;
    attitude_output_t out;

    hal_read_sensors(&sample);
    attitude_step(att, &sample, &out);
    hal_write_attitude(&out);
}
