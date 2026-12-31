cmake_minimum_required(VERSION 3.20)
project(lekiwi_server LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

set(LEKIWI_INCLUDE_DIRS
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/generated
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)

set(LEKIWI_CORE_SOURCES
  src/serial_port_posix.cpp
  src/feetech_bus.cpp
  src/kinematics.cpp
  src/calibration.cpp
  src/controller.cpp
)

add_library(lekiwi_core STATIC ${LEKIWI_CORE_SOURCES})
target_include_directories(lekiwi_core PUBLIC ${LEKIWI_INCLUDE_DIRS})
target_link_libraries(lekiwi_core PUBLIC Threads::Threads)

add_executable(lekiwi-server src/main.cpp src/http_server.cpp)
target_include_directories(lekiwi-server PRIVATE ${LEKIWI_INCLUDE_DIRS})
target_link_libraries(lekiwi-server PRIVATE lekiwi_core Threads::Threads)

enable_testing()
add_executable(test_feetech_frames tests/test_feetech_frames.cpp)
target_link_libraries(test_feetech_frames PRIVATE lekiwi_core)
add_test(NAME test_feetech_frames COMMAND test_feetech_frames)

add_executable(test_serial_pty tests/test_serial_pty.cpp)
target_link_libraries(test_serial_pty PRIVATE lekiwi_core)
add_test(NAME test_serial_pty COMMAND test_serial_pty)

add_executable(test_kinematics_parity tests/test_kinematics_parity.cpp)
target_link_libraries(test_kinematics_parity PRIVATE lekiwi_core)
target_compile_definitions(test_kinematics_parity PRIVATE GOLDEN_JSON_PATH="${CMAKE_CURRENT_SOURCE_DIR}/tests/data/ik_golden.json")
add_test(NAME test_kinematics_parity COMMAND test_kinematics_parity)

add_executable(test_controller_mock tests/test_controller_mock.cpp)
target_link_libraries(test_controller_mock PRIVATE lekiwi_core)
target_compile_definitions(test_controller_mock PRIVATE TEST_TMP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/build-test-tmp")
add_test(NAME test_controller_mock COMMAND test_controller_mock)
