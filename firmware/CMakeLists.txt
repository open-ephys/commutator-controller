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

add_executable(commutator)

# Firmware version, from the most recent fw-vMAJOR.MINOR.PATCH tag. A build of
# a tagged commit gets MAJOR.MINOR.PATCH; a later commit gets git describe's
# suffix, for example 1.0.0-3-gabc1234-dirty. With no fw-v tag in the history,
# the version is 0.0.0 with the commit, for example 0.0.0-gabc1234. Without
# git, for example from a zip download, it is 0.0.0-unknown.
set(FIRMWARE_VERSION "0.0.0-unknown")
find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} describe --tags --match "fw-v*" --dirty --always --abbrev=7
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        OUTPUT_VARIABLE git_describe
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE git_result
        ERROR_QUIET)
    if(git_result EQUAL 0)
        if(git_describe MATCHES "^fw-v([0-9]+\\.[0-9]+\\.[0-9]+)(-.*)?$")
            set(FIRMWARE_VERSION "${CMAKE_MATCH_1}${CMAKE_MATCH_2}")
        elseif(git_describe MATCHES "^([0-9a-f]+)(-dirty)?$")
            # --always gives only the commit when no fw-v tag is found
            set(FIRMWARE_VERSION "0.0.0-g${CMAKE_MATCH_1}${CMAKE_MATCH_2}")
        endif()
    endif()

    # CMake reads git only when it configures. Configure again when the log of
    # HEAD changes, so a new commit or checkout updates the version. A new tag
    # or uncommitted changes still need a manual configure.
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse --git-path logs/HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        OUTPUT_VARIABLE git_file
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
    get_filename_component(git_file "${git_file}" ABSOLUTE BASE_DIR ${CMAKE_CURRENT_LIST_DIR})
    if(EXISTS "${git_file}")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${git_file}")
    endif()
endif()
message(STATUS "Firmware version: ${FIRMWARE_VERSION}")
file(WRITE ${CMAKE_BINARY_DIR}/firmware-version.txt "${FIRMWARE_VERSION}")

pico_set_program_name(commutator "open-ephys-commutator")
pico_set_program_version(commutator "${FIRMWARE_VERSION}")
target_compile_definitions(commutator PRIVATE FIRMWARE_VERSION="${FIRMWARE_VERSION}")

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
    hardware_pio
    hardware_clocks
    ArduinoJson)

# Add the standard include files to the build
target_include_directories(commutator PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}
  ${CMAKE_CURRENT_LIST_DIR}/.. # for our common lwipopts or any other standard includes, if required
)

set(FIRMWARE_SOURCES
        main.cpp
        message.cpp
        motion.cpp
        ltc4425.cpp
        is32fl3193.cpp
        tmc2130.cpp
        rotor.cpp
        ramp.cpp
        step_output.cpp
        cap1296.cpp
        device_config.cpp
        io.cpp
        )

target_sources(commutator PRIVATE
        ${FIRMWARE_SOURCES}
        )

pico_generate_pio_header(commutator ${CMAKE_CURRENT_LIST_DIR}/step_output.pio)

# Enable warnings for this project's sources, but not for the SDK or libraries
set_source_files_properties(${FIRMWARE_SOURCES} PROPERTIES
        COMPILE_OPTIONS "-Wall;-Wextra")


add_subdirectory(arduinojson)

# Produce UF2, BIN, map and disassembly files
pico_add_extra_outputs(commutator)

add_compile_definitions(PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64)