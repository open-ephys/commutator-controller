#pragma once

#include <cstdint>

// Largest position that is accepted, in microsteps. A double can represent any
// position up to this limit to better than 1/1000 of a microstep.
#define MOTION_MAX_STEPS (1LL << 43)

// Converts between the host's position, in turns of the commutator, and the
// rotor's position, in microsteps. The target keeps fractions of a microstep, so
// rounding errors do not accumulate over successive commands.
struct motion_t {
    double steps_per_turn; // Negative if motor and commutator turn in opposite directions
    double origin;         // Host position that corresponds to microstep 0, in turns
    double target;         // Commanded host position, in turns
    bool referenced;       // The host's position is tied to the rotor's position
    bool position_lost;    // Motor power was removed since the host last set the reference
};

void motion_init(motion_t *motion, double steps_per_turn);

// Each of these returns false, and changes nothing, if the resulting position is
// not finite or is out of range.

// Move the target by a number of turns.
bool motion_turn(motion_t *motion, double turns);

// Move the target to a position. Without a reference, the position becomes the
// reference: it is assigned to the present target, which does not move.
bool motion_set_position(motion_t *motion, double position);

// Assign a position to the present target, which does not move, and clear
// position_lost.
bool motion_set_reference(motion_t *motion, double position);

// Make the rotor's position the target and discard the reference.
void motion_hold(motion_t *motion, int64_t steps);

// Target in microsteps, rounded to the nearest one.
int64_t motion_target_steps(const motion_t *motion);

// Host position that corresponds to a rotor position.
double motion_position(const motion_t *motion, int64_t steps);
