#include "step_output.h"

#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "pico/stdlib.h"

#include "pindefs.h"
#include "step_output.pio.h"

#define STEP_PIO pio0

static uint sm;
static uint offset;
static float clock_hz;

void step_output_init()
{
    clock_hz = (float)clock_get_hz(clk_sys);
    sm = (uint)pio_claim_unused_sm(STEP_PIO, true);
    offset = (uint)pio_add_program(STEP_PIO, &step_output_program);

    pio_sm_config config = step_output_program_get_default_config(offset);
    sm_config_set_out_pins(&config, TMC2130_DIR, 1);
    sm_config_set_sideset_pins(&config, TMC2130_STEP);
    sm_config_set_out_shift(&config, true, false, 32);
    sm_config_set_fifo_join(&config, PIO_FIFO_JOIN_TX);

    uint32_t pins = 1u << TMC2130_DIR | 1u << TMC2130_STEP;
    pio_sm_set_pins_with_mask(STEP_PIO, sm, 0, pins);
    pio_sm_set_pindirs_with_mask(STEP_PIO, sm, pins, pins);
    pio_gpio_init(STEP_PIO, TMC2130_DIR);
    pio_gpio_init(STEP_PIO, TMC2130_STEP);

    pio_sm_init(STEP_PIO, sm, offset, &config);
    pio_sm_set_enabled(STEP_PIO, sm, true);
}

void step_output_push(int direction, float interval)
{
    uint32_t cycles = (uint32_t)(interval * clock_hz + 0.5f);
    uint32_t delay = cycles > step_output_OVERHEAD_CYCLES ? cycles - step_output_OVERHEAD_CYCLES : 0;
    pio_sm_put(STEP_PIO, sm, delay << 1 | (direction > 0));
}

unsigned int step_output_pending()
{
    return pio_sm_get_tx_fifo_level(STEP_PIO, sm);
}

unsigned int step_output_abort()
{
    pio_sm_set_enabled(STEP_PIO, sm, false);
    unsigned int discarded = pio_sm_get_tx_fifo_level(STEP_PIO, sm);
    pio_sm_clear_fifos(STEP_PIO, sm);

    // A step that has left the queue is made in less than 1 us
    pio_sm_set_enabled(STEP_PIO, sm, true);
    busy_wait_us(2);

    // End the delay after that step
    pio_sm_set_enabled(STEP_PIO, sm, false);
    pio_sm_restart(STEP_PIO, sm);
    pio_sm_exec(STEP_PIO, sm, pio_encode_jmp(offset));
    pio_sm_set_enabled(STEP_PIO, sm, true);

    return discarded;
}
