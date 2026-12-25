/* What the unit does every 10 ms: read the sensors, update the attitude, write it out. */
#ifndef APP_H
#define APP_H

#include "attitude.h"

void app_step(attitude_t *att);

#endif
