/* The only way in and out of the flight software. Each platform provides these two functions.
 * hal_sim.c is the laptop version. */
#ifndef HAL_H
#define HAL_H

#include "attitude.h"

/* Fill in the newest readings. A sensor with nothing new has its valid flag set to false. */
void hal_read_sensors(sensor_sample_t *sample);

void hal_write_attitude(const attitude_output_t *out);

#endif
