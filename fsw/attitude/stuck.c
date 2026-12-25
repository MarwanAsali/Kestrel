#include "stuck.h"

void stuck_init(stuck_detector_t *detector, uint32_t limit)
{
    vec3_t zero = {0.0f, 0.0f, 0.0f};
    detector->last = zero;
    detector->same_count = 0;
    detector->limit = limit;
}

void stuck_add_reading(stuck_detector_t *detector, vec3_t reading)
{
    bool same = reading.x == detector->last.x && reading.y == detector->last.y
             && reading.z == detector->last.z;

    if (!same || detector->same_count == 0) {
        detector->last = reading;
        detector->same_count = 1;
    } else if (detector->same_count < detector->limit) {
        detector->same_count++; /* stops at the limit, so it can never overflow */
    }
}

bool stuck_is_stuck(const stuck_detector_t *detector)
{
    return detector->same_count >= detector->limit;
}
