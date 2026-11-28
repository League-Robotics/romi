# Host build of the Romi firmware core, the simulated robot and the C++ tests.
# (The 32U4 build is firmware/arduino + docker/avr, ticket 010.)
#
# REGISTRATION POINTS -- every list below is a glob with CONFIGURE_DEPENDS, so
# tickets add files and never edit this file:
#   firmware/core/src/**/*.cpp   -> library romi_fw_core
#   sim/CMakeLists.txt           -> library romi_sim_lib, executable romi_sim
#                                   (owned by ticket 005 after ticket 001)
#   tests/cpp/**/*.cpp           -> executable romi_fw_tests (ctest "romi_fw");
#                                   every .cpp under tests/cpp/<area>/ is
#                                   compiled (test_*.cpp and support/*.cpp)
cmake_minimum_required(VERSION 3.16)
project(romi LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()

add_compile_options(-Wall -Wextra)

# ---- Firmware core: portable, no heap, no Arduino ------------------------------
file(GLOB_RECURSE ROMI_FW_CORE_SOURCES CONFIGURE_DEPENDS
     ${CMAKE_SOURCE_DIR}/firmware/core/src/*.cpp)
add_library(romi_fw_core STATIC ${ROMI_FW_CORE_SOURCES})
# `include` is the public contract; `src` is exposed so that unit tests can
# include a sub-module's private headers (e.g. "motion/profile.h").
target_include_directories(romi_fw_core PUBLIC
  ${CMAKE_SOURCE_DIR}/firmware/core/include
  ${CMAKE_SOURCE_DIR}/firmware/core/src)
target_compile_options(romi_fw_core PRIVATE -fno-exceptions -fno-rtti)

# ---- Simulated robot --------------------------------------------------------
# sim/CMakeLists.txt must define: STATIC library `romi_sim_lib` (public include
# dir sim/include; links romi_fw_core) and executable `romi_sim`.
add_subdirectory(sim)

# ---- Tests ------------------------------------------------------------------
enable_testing()
file(GLOB_RECURSE ROMI_FW_TEST_SOURCES CONFIGURE_DEPENDS
     ${CMAKE_SOURCE_DIR}/tests/cpp/*.cpp)
list(FILTER ROMI_FW_TEST_SOURCES EXCLUDE REGEX "/tests/cpp/main\\.cpp$")
add_executable(romi_fw_tests tests/cpp/main.cpp ${ROMI_FW_TEST_SOURCES})
target_include_directories(romi_fw_tests PRIVATE
  ${CMAKE_SOURCE_DIR}/tests/cpp/third_party   # #include "doctest/doctest.h"
  ${CMAKE_SOURCE_DIR}/tests/cpp)              # #include "motion/support/plant.h"
target_link_libraries(romi_fw_tests PRIVATE romi_sim_lib romi_fw_core)
add_test(NAME romi_fw COMMAND romi_fw_tests)
