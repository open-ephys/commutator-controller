// Board definition for the Open Ephys Commutator Controller.
//
// This is the stock "pico" board with a usable flash size of 2 MiB less one
// 4 KiB sector. That sector holds the device configuration (see
// device_config.cpp). The linker fails with "region 'FLASH' overflowed" if the
// firmware is too large to leave it free.

#pragma once

// pico_cmake_set PICO_PLATFORM=rp2040

// pico_cmake_set_default PICO_FLASH_SIZE_BYTES = ((2 * 1024 * 1024) - (4 * 1024))
#define PICO_FLASH_SIZE_BYTES ((2 * 1024 * 1024) - (4 * 1024))

#include "boards/pico.h"
