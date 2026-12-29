#pragma once

#include <cstdint>

#include "AccelStepper.h"
#include "tmc2130.h"

// Turn speed and acceleration (defined at the motor itself)
#define SPEED_RPM 100
#define ACCEL_RPMM 100

// Stepper and driver parameters
#define DETENTS 200
#define USTEPS_PER_REV (DETENTS * USTEPS_PER_STEP)

typedef struct rotor_t
{
    AccelStepper motor;
    int64_t origin; // Rotor position at the motor's step 0, in microsteps
    int64_t target; // In microsteps
    bool enabled;
} rotor_t;

void rotor_init(rotor_t *rotor);

// Energize or release the motor. Releasing it ends any motion immediately.
void rotor_enable(rotor_t *rotor, bool enable);

void rotor_move_to(rotor_t *rotor, int64_t target);

// Decelerate to a stop
void rotor_stop(rotor_t *rotor);

// Step the motor when a step is due. Call as often as possible.
void rotor_run(rotor_t *rotor);

// Position in microsteps
int64_t rotor_position(rotor_t *rotor);

bool rotor_is_running(rotor_t *rotor);
void rotor_set_fast_accel(rotor_t *rotor);
void rotor_set_nominal_accel(rotor_t *rotor);
