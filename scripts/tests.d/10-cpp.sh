#!/usr/bin/env bash
# Level 1/2: host C++ build and doctest suite (codec vectors, firmware core
# stepped, sim, integration). Needs only cmake and a C++11 compiler.
set -euo pipefail
cd "$(dirname "$0")/../.."
BUILD=build/cpp
cmake -S . -B "$BUILD" -DCMAKE_BUILD_TYPE=Debug >/dev/null
cmake --build "$BUILD" -j "$(sysctl -n hw.ncpu 2>/dev/null || nproc)"
ctest --test-dir "$BUILD" --output-on-failure
