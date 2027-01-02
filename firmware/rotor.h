#pragma once

#include <cstdint>

#include "ramp.h"
#include "step_output.h"
#include "tmc2130.h"

// Turn speed and acceleration (defined at the motor itself)
#define SPEED_RPM 100
#define ACCEL_RPMM 100

// Stepper and driver parameters
#define DETENTS 200
#define USTEPS_PER_REV (DETENTS * USTEPS_PER_STEP)

typedef struct rotor_t
{
    ramp_t ramp; // In microsteps
    ramp_step_t queue[STEP_OUTPUT_QUEUE_LENGTH]; // Most recent steps given to the step output
    uint32_t queue_end; // Index of the next step in the queue
    bool enabled;
} rotor_t;

void rotor_init(rotor_t *rotor);

// Energize or release the motor. Releasing it ends any motion immediately.
void rotor_enable(rotor_t *rotor, bool enable);

void rotor_move_to(rotor_t *rotor, int64_t target);

// Decelerate to a stop
void rotor_stop(rotor_t *rotor);

// Add a step to the step output's queue if it is running low. Call as often as
// possible. At full speed, a full queue lasts about 375 us.
void rotor_run(rotor_t *rotor);

// Position in microsteps
int64_t rotor_position(const rotor_t *rotor);

bool rotor_is_running(const rotor_t *rotor);
void rotor_set_fast_accel(rotor_t *rotor);
void rotor_set_nominal_accel(rotor_t *rotor);
