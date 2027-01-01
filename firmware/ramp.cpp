#include "ramp.h"

#include <algorithm>
#include <cmath>

// Steps are made half way between positions. A motion from rest to rest
// therefore has half a step of travel before its first step and after its last.
#define REST_DISTANCE 0.5f

void ramp_init(ramp_t *ramp, float max_speed, float acceleration)
{
    *ramp = {};
    ramp->max_speed = max_speed;
    ramp->acceleration = acceleration;
}

bool ramp_next(ramp_t *ramp, ramp_step_t *step)
{
    if (ramp->direction == 0)
    {
        if (ramp->position == ramp->target)
            return false;

        ramp->direction = ramp->target > ramp->position ? 1 : -1;
        ramp->stop_distance = REST_DISTANCE;
    }

    ramp->position += ramp->direction;
    step->direction = ramp->direction;

    // The distance needed to stop changes by one for each step at full
    // acceleration. It is negative here if the target has been passed.
    float remaining = (float)(ramp->direction * (ramp->target - ramp->position));
    float max_stop_distance = ramp->max_speed * ramp->max_speed / (2.0f * ramp->acceleration);
    float limit = std::min(max_stop_distance, remaining - REST_DISTANCE);
    float now = ramp->stop_distance;
    float next = std::max(now - 1.0f, std::min(now + 1.0f, limit));

    // speed = sqrt(2 * acceleration * stop distance), and the mean speed between
    // two steps is the mean of the speeds at the steps
    float scale = std::sqrt(2.0f * ramp->acceleration);
    if (next < REST_DISTANCE)
    {
        step->interval = 2.0f * std::sqrt(now) / scale;
        ramp->direction = 0;
    }
    else
    {
        step->interval = 2.0f / (scale * (std::sqrt(now) + std::sqrt(next)));
        ramp->stop_distance = next;
    }

    return true;
}

void ramp_stop(ramp_t *ramp)
{
    int64_t steps = ramp->direction == 0 ? 0 : 1 + (int64_t)std::ceil(ramp->stop_distance - REST_DISTANCE);
    ramp->target = ramp->position + ramp->direction * steps;
}

void ramp_reset(ramp_t *ramp, int64_t position)
{
    ramp->position = position;
    ramp->target = position;
    ramp->direction = 0;
}

void ramp_set_acceleration(ramp_t *ramp, float acceleration)
{
    ramp->stop_distance = std::max(REST_DISTANCE, ramp->stop_distance * ramp->acceleration / acceleration);
    ramp->acceleration = acceleration;
}
