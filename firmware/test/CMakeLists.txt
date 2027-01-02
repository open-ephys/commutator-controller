# Tests of the firmware's motion and message handling. They run on the
# development computer, not on the controller.

cmake_minimum_required(VERSION 3.13)
project(commutator_test CXX)

set(CMAKE_CXX_STANDARD 17)
set(FIRMWARE_DIR ${CMAKE_CURRENT_LIST_DIR}/..)

add_executable(commutator_test
        test.cpp
        ${FIRMWARE_DIR}/message.cpp
        ${FIRMWARE_DIR}/motion.cpp
        ${FIRMWARE_DIR}/rotor.cpp
        ${FIRMWARE_DIR}/accelstepper/AccelStepper.cpp)

target_include_directories(commutator_test PRIVATE
        stub
        ${FIRMWARE_DIR}
        ${FIRMWARE_DIR}/accelstepper
        ${FIRMWARE_DIR}/arduinojson/src)

enable_testing()
add_test(NAME commutator_test COMMAND commutator_test)
