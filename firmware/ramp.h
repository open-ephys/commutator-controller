#pragma once

#include <cstdint>

// Generates the steps of a motion that accelerates and decelerates at a constant
// rate. The target can change at any time.
struct ramp_t {
    int64_t position;    // After the most recently generated step
    int64_t target;
    int direction;       // 1 or -1, or 0 at rest
    float stop_distance; // Steps needed to stop from the speed at the next step
    float max_speed;     // Steps/s
    float acceleration;  // Steps/s^2
};

struct ramp_step_t {
    int direction;  // 1 or -1
    float interval; // Time until the next step can be made, in seconds
};

void ramp_init(ramp_t *ramp, float max_speed, float acceleration);

// Generate the next step. Returns false if the ramp is at rest at its target.
bool ramp_next(ramp_t *ramp, ramp_step_t *step);

// Move the target to the nearest position at which the ramp can stop
void ramp_stop(ramp_t *ramp);

// Put the ramp at rest at a position
void ramp_reset(ramp_t *ramp, int64_t position);

// Change the acceleration without changing the present speed
void ramp_set_acceleration(ramp_t *ramp, float acceleration);
