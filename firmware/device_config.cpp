#include "device_config.h"

#include <ArduinoJson.h>
#include <cstdint>
#include <cstdio>

#include "pico/stdlib.h"

// Location of the configuration sector. Units in the field have their
// configuration stored here, so this address must never change.
#define DEVICE_CONFIG_ADDR 0x101FF000u
#define DEVICE_CONFIG_SIZE 4096u

// PICO_FLASH_SIZE_BYTES sets the region that the linker can place firmware in
static_assert(XIP_BASE + PICO_FLASH_SIZE_BYTES <= DEVICE_CONFIG_ADDR,
              "Firmware could overlap the device configuration. Check that PICO_BOARD is 'commutator' "
              "and delete build directories that were configured for another board.");

bool device_config_read(device_config_t *config)
{
    *config = {};

    // Flash is memory mapped. Parsing stops at the end of the JSON object, so
    // the contents of the rest of the sector are ignored.
    JsonDocument doc;
    auto error = deserializeJson(doc, reinterpret_cast<const char *>(DEVICE_CONFIG_ADDR), DEVICE_CONFIG_SIZE);
    if (error || !doc.is<JsonObject>())
        return false;

    snprintf(config->part_number, sizeof(config->part_number), "%s", doc["part_number"] | "");
    snprintf(config->board_rev, sizeof(config->board_rev), "%s", doc["board_rev"] | "");
    config->gear_ratio = doc["gear_ratio"] | 0.0;

    return true;
}
