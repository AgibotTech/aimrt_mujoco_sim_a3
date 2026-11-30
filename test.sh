#!/bin/bash

set -e

cmake -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DAIMRT_MUJOCO_SIM_INSTALL=ON \
    -DCMAKE_INSTALL_PREFIX=./build/install \
    -DAIMRT_MUJOCO_SIM_BUILD_TESTS=ON \
    "$@"

cmake --build build --config Release --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-$(nproc)}"

cmake --build build --config Release --target test

