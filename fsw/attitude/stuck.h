/* Detects a sensor that keeps repeating exactly the same reading. Real readings always carry
 * a little noise, so many identical ones in a row mean the sensor has frozen. */
#ifndef STUCK_H
#define STUCK_H

#include <stdbool.h>
#include <stdint.h>

#include "vec3.h"

typedef struct {
    vec3_t last;
    uint32_t same_count; /* how many times in a row we have seen this reading */
    uint32_t limit;      /* stuck once same_count reaches this */
} stuck_detector_t;

void stuck_init(stuck_detector_t *detector, uint32_t limit);

/* Give the detector a new, finite reading. */
void stuck_add_reading(stuck_detector_t *detector, vec3_t reading);

bool stuck_is_stuck(const stuck_detector_t *detector);

#endif
