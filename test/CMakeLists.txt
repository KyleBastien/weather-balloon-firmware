cmake_minimum_required(VERSION 3.14)
project(weather_balloon_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- Coverage instrumentation (applied to the firmware modules under test) ---
option(WB_COVERAGE "Enable gcov/lcov coverage instrumentation" ON)
if(WB_COVERAGE)
  add_compile_options(-O0 -g --coverage -fprofile-arcs -ftest-coverage)
  add_link_options(--coverage)
endif()

# --- GoogleTest (fetched) ---
include(FetchContent)
FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG        v1.15.2
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

enable_testing()
include(GoogleTest)

set(REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(SRC_DIR ${REPO_ROOT}/src)
set(FAKES_DIR ${CMAKE_CURRENT_SOURCE_DIR}/fakes)

# Firmware modules under test (the coverage denominator).
set(FIRMWARE_SOURCES
  ${SRC_DIR}/wb_state.cpp
  ${SRC_DIR}/wb_geo.cpp
  ${SRC_DIR}/wb_gps.cpp
  ${SRC_DIR}/wb_logging.cpp
  ${SRC_DIR}/wb_wind.cpp
  ${SRC_DIR}/wb_cutdown.cpp
  ${SRC_DIR}/wb_flight.cpp
  ${SRC_DIR}/wb_main.cpp
)

# Host fake layer (NOT part of the coverage denominator; filtered out by lcov).
set(FAKE_SOURCES
  ${FAKES_DIR}/fake_state.cpp
)

# The firmware compiles against the fakes: fakes dir must precede everything so
# <Arduino.h>, <TinyGPS++.h>, etc. resolve to the host stubs.
add_library(firmware_under_test STATIC ${FIRMWARE_SOURCES} ${FAKE_SOURCES})
target_include_directories(firmware_under_test PUBLIC ${FAKES_DIR} ${SRC_DIR})

set(TEST_SOURCES
  test_geo_math.cpp
  test_wind_profile.cpp
  test_cutdown.cpp
  test_flight_state.cpp
  test_gps_freshness.cpp
  test_csv_logging.cpp
  test_setup_loop.cpp
)

add_executable(wb_tests ${TEST_SOURCES})
target_include_directories(wb_tests PRIVATE ${FAKES_DIR} ${SRC_DIR})
target_link_libraries(wb_tests PRIVATE firmware_under_test GTest::gtest_main)

gtest_discover_tests(wb_tests)
