#pragma once

// Replaces the parts of the Pico SDK that the tested sources use. Time is
// simulated, and step pulses move a simulated motor.

#include <cstdint>

typedef unsigned int uint;

uint64_t get_absolute_time();
uint64_t to_us_since_boot(uint64_t time);
void sleep_us(uint64_t us);
void gpio_init(uint pin);
void gpio_set_dir(uint pin, bool output);
void gpio_put(uint pin, bool value);
