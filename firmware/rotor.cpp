#include "rotor.h"

#include <algorithm>

#define MAX_SPEED_SPS (USTEPS_PER_REV * SPEED_RPM / 60.0L)
#define MAX_ACCEL_SPSS (USTEPS_PER_REV * ACCEL_RPMM / 60.0L)
#define MAX_ACCEL_SPSS_BUTTON (2 * MAX_ACCEL_SPSS)

// AccelStepper counts steps with 32 bits. Longer moves are made in parts.
#define MAX_MOVE_STEPS ((int64_t)1 << 30)

static void update_motor_target(rotor_t *rotor)
{
    int64_t steps = std::clamp(rotor->target - rotor->origin, -MAX_MOVE_STEPS, MAX_MOVE_STEPS);
    rotor->motor.moveTo((long)steps);
}

// Move the origin to the present position. This ends any motion immediately.
static void rebase(rotor_t *rotor)
{
    rotor->origin += rotor->motor.currentPosition();
    rotor->motor.setCurrentPosition(0);
}

void rotor_init(rotor_t *rotor)
{
    tmc2130_init();

    // Stepper motor configuration
    rotor->motor.setMaxSpeed(MAX_SPEED_SPS);
    rotor->motor.setAcceleration(MAX_ACCEL_SPSS);
    rotor->motor.setMinPulseWidth(2);
}

void rotor_enable(rotor_t *rotor, bool enable)
{
    if (enable == rotor->enabled)
        return;

    if (enable)
    {
        // The driver loses its settings if its supply drops too low while the
        // motor is off
        tmc2130_init();
    }
    else
    {
        rebase(rotor);
        rotor->target = rotor->origin;
    }

    tmc2130_enable(enable);
    rotor->enabled = enable;
}

void rotor_move_to(rotor_t *rotor, int64_t target)
{
    rotor->target = target;
    update_motor_target(rotor);
}

void rotor_stop(rotor_t *rotor)
{
    if (rotor_is_running(rotor))
    {
        rotor->motor.stop();
        rotor->target = rotor->origin + rotor->motor.targetPosition();
    }
}

void rotor_run(rotor_t *rotor)
{
    if (rotor->motor.run())
        return;

    if (rotor->motor.currentPosition() != 0)
        rebase(rotor);

    if (rotor->target != rotor->origin)
        update_motor_target(rotor);
}

int64_t rotor_position(rotor_t *rotor)
{
    return rotor->origin + rotor->motor.currentPosition();
}

bool rotor_is_running(rotor_t *rotor)
{
    return rotor->motor.speed() != 0.0f || rotor_position(rotor) != rotor->target;
}

void rotor_set_fast_accel(rotor_t *rotor)
{
    rotor->motor.setAcceleration(MAX_ACCEL_SPSS_BUTTON);
}

void rotor_set_nominal_accel(rotor_t *rotor)
{
    rotor->motor.setAcceleration(MAX_ACCEL_SPSS);
}
