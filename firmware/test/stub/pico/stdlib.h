#pragma once

// Replaces the parts of the Pico SDK that the tested sources use

typedef unsigned int uint;

void gpio_put(uint pin, bool value);
