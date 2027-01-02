#include "motion.h"

#include <cmath>

static bool in_range(const motion_t *motion, double origin, double target)
{
    // Comparisons with NaN are false
    return std::fabs(target * motion->steps_per_turn) <= (double)MOTION_MAX_STEPS &&
           std::fabs((target - origin) * motion->steps_per_turn) <= (double)MOTION_MAX_STEPS;
}

void motion_init(motion_t *motion, double steps_per_turn)
{
    motion->steps_per_turn = steps_per_turn;
    motion->origin = 0.0;
    motion->target = 0.0;
    motion->referenced = false;
    motion->position_lost = true;
}

bool motion_turn(motion_t *motion, double turns)
{
    double target = motion->target + turns;
    if (!in_range(motion, motion->origin, target))
        return false;

    motion->target = target;
    return true;
}

static bool assign_position(motion_t *motion, double position)
{
    double origin = motion->origin + (position - motion->target);
    if (!in_range(motion, origin, position))
        return false;

    motion->origin = origin;
    motion->target = position;
    motion->referenced = true;
    return true;
}

bool motion_set_position(motion_t *motion, double position)
{
    if (!motion->referenced)
        return assign_position(motion, position);

    if (!in_range(motion, motion->origin, position))
        return false;

    motion->target = position;
    return true;
}

bool motion_set_reference(motion_t *motion, double position)
{
    if (!assign_position(motion, position))
        return false;

    motion->position_lost = false;
    return true;
}

void motion_hold(motion_t *motion, int64_t steps)
{
    motion->target = motion_position(motion, steps);
    motion->referenced = false;
}

int64_t motion_target_steps(const motion_t *motion)
{
    return std::llround((motion->target - motion->origin) * motion->steps_per_turn);
}

double motion_position(const motion_t *motion, int64_t steps)
{
    return motion->origin + (double)steps / motion->steps_per_turn;
}
