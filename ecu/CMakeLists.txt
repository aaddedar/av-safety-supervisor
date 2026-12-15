cmake_minimum_required(VERSION 3.16)
project(safety_ecu LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()

add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

# Logic that does not depend on Linux: unit-testable anywhere.
add_library(sup_core
  src/crc8.cpp
  src/e2e.cpp
  src/messages.cpp
  src/safety_state.cpp)
target_include_directories(sup_core PUBLIC include)

add_executable(safety_ecu src/main.cpp src/can_socket.cpp)
target_link_libraries(safety_ecu PRIVATE sup_core)

option(SUP_BUILD_TESTS "Build unit tests" ON)
if(SUP_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(sup_tests
    tests/test_crc8.cpp
    tests/test_messages.cpp
    tests/test_e2e.cpp
    tests/test_safety_state.cpp)
  target_link_libraries(sup_tests PRIVATE sup_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(sup_tests)
endif()
