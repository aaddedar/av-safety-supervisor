cmake_minimum_required(VERSION 3.16)
project(safety_ecu LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)  # sup_core is also linked into a shared library
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()

add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

# Platform-independent safety logic: no OS, no bus driver. Portable to a microcontroller.
add_library(sup_core STATIC
  src/crc8.cpp
  src/e2e.cpp
  src/messages.cpp
  src/safety_state.cpp
  src/supervisor.cpp
  src/dem.cpp
  src/uds.cpp
  src/safety_ecu.cpp)
target_include_directories(sup_core PUBLIC include)

# Linux ECU process (SocketCAN + ISO-TP)
add_executable(safety_ecu src/main.cpp src/can_socket.cpp)
target_link_libraries(safety_ecu PRIVATE sup_core)

# Shared library for the deterministic software-in-the-loop runner (sim/sil.py)
add_library(sup_capi SHARED src/c_api.cpp)
target_link_libraries(sup_capi PRIVATE sup_core)

option(SUP_BUILD_TESTS "Build unit tests" ON)
if(SUP_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(sup_tests
    tests/test_crc8.cpp
    tests/test_messages.cpp
    tests/test_e2e.cpp
    tests/test_safety_state.cpp
    tests/test_supervisor.cpp
    tests/test_dem.cpp
    tests/test_uds.cpp
    tests/test_safety_ecu.cpp)
  target_link_libraries(sup_tests PRIVATE sup_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(sup_tests)
endif()
