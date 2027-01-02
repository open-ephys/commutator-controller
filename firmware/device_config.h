#pragma once

// Read-only access to the hardware configuration of the complete device that
// this controller is part of. It is a JSON object stored as text in its own
// sector of flash, for example:
//
//   {"part_number": "OEPS-7758", "board_rev": "J", "gear_ratio": 2.0}
//
// Firmware images never include this sector, so the configuration survives
// firmware updates. See README.md for how to write it.

struct device_config_t {
    char part_number[32]; // Part number of the complete device
    char board_rev[8];    // PCB revision
    double gear_ratio;    // Motor turns per commutator turn. Negative if they turn in opposite directions
};

// Reads the stored configuration into `config`. Missing or mistyped fields are
// left empty or zero, and text that is too long is truncated. Returns false, with
// every field empty or zero, if the sector does not hold a JSON object.
bool device_config_read(device_config_t *config);
