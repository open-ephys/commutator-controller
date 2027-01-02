#include "rotor.h"

#define MAX_SPEED_SPS (USTEPS_PER_REV * SPEED_RPM / 60.0f)
#define MAX_ACCEL_SPSS (USTEPS_PER_REV * ACCEL_RPMM / 60.0f)
#define MAX_ACCEL_SPSS_BUTTON (2 * MAX_ACCEL_SPSS)

// Steps are added to the queue until they last this long, in seconds, or until the
// queue is full. A new target only affects steps that are not in the queue yet, so
// this keeps the response fast at low speed.
#define QUEUE_TIME 1e-3f

static const ramp_step_t &queued_step(const rotor_t *rotor, uint32_t age)
{
    return rotor->queue[(rotor->queue_end - 1 - age) % STEP_OUTPUT_QUEUE_LENGTH];
}

// Position before the most recent steps
static int64_t position_before(const rotor_t *rotor, unsigned int steps)
{
    int64_t position = rotor->ramp.position;
    for (unsigned int i = 0; i < steps; i++)
        position -= queued_step(rotor, i).direction;
    return position;
}

void rotor_init(rotor_t *rotor)
{
    *rotor = {};
    ramp_init(&rotor->ramp, MAX_SPEED_SPS, MAX_ACCEL_SPSS);
    step_output_init();
    tmc2130_init();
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
        ramp_reset(&rotor->ramp, position_before(rotor, step_output_abort()));
    }

    tmc2130_enable(enable);
    rotor->enabled = enable;
}

void rotor_move_to(rotor_t *rotor, int64_t target)
{
    rotor->ramp.target = target;
}

void rotor_stop(rotor_t *rotor)
{
    ramp_stop(&rotor->ramp);
}

void rotor_run(rotor_t *rotor)
{
    unsigned int pending = step_output_pending();
    if (pending == STEP_OUTPUT_QUEUE_LENGTH)
        return;

    float queued_time = 0.0f;
    for (unsigned int i = 0; i < pending; i++)
        queued_time += queued_step(rotor, i).interval;
    if (queued_time >= QUEUE_TIME)
        return;

    ramp_step_t step;
    if (ramp_next(&rotor->ramp, &step))
    {
        rotor->queue[rotor->queue_end++ % STEP_OUTPUT_QUEUE_LENGTH] = step;
        step_output_push(step.direction, step.interval);
    }
}

int64_t rotor_position(const rotor_t *rotor)
{
    return position_before(rotor, step_output_pending());
}

bool rotor_is_running(const rotor_t *rotor)
{
    return rotor->ramp.direction != 0 || rotor->ramp.position != rotor->ramp.target || step_output_pending() != 0;
}

void rotor_set_fast_accel(rotor_t *rotor)
{
    ramp_set_acceleration(&rotor->ramp, MAX_ACCEL_SPSS_BUTTON);
}

void rotor_set_nominal_accel(rotor_t *rotor)
{
    ramp_set_acceleration(&rotor->ramp, MAX_ACCEL_SPSS);
}
