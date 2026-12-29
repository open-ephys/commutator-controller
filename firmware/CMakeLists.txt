# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NEVER EDIT THE NEXT LINES for Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.1.0)
set(toolchainVersion 13_2_Rel1)
set(picotoolVersion 2.1.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards CACHE STRING "Custom board header directories")
set(PICO_BOARD commutator CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(commutator C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
add_compile_definitions(PICO_STDIO_USB_CONNECTION_WITHOUT_DTR)
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1
add_executable(commutator)

pico_set_program_name(commutator "open-ephys-commutator")
pico_set_program_version(commutator "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(commutator 0)
pico_enable_stdio_usb(commutator 1)

# Add the standard library to the build
target_link_libraries(commutator PRIVATE
    pico_stdlib
    pico_time
    pico_multicore
    pico_bootsel_via_double_reset
    hardware_adc
    hardware_i2c
    hardware_spi
    hardware_flash
    ArduinoJson)

# Add the standard include files to the build
target_include_directories(commutator PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}
  ${CMAKE_CURRENT_LIST_DIR}/.. # for our common lwipopts or any other standard includes, if required
   accelstepper
)

target_sources(commutator PRIVATE
        main.cpp
        ltc4425.cpp
        is32fl3193.cpp
        tmc2130.cpp
        rotor.cpp
        cap1296.cpp
        device_config.cpp
        accelstepper/AccelStepper.cpp
        io.cpp
        )


add_subdirectory(arduinojson)

add_compile_options(-Wall -Wextra -Wpedantic)
add_compile_definitions(PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64)