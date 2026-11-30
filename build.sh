#!/bin/bash

set -e

if [ -d ./build/install ]; then
    rm -rf ./build/install
fi

cmake -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DAIMRT_MUJOCO_SIM_INSTALL=ON \
    -DCMAKE_INSTALL_PREFIX=./build/install \
    -DAIMRT_MUJOCO_SIM_BUILD_WITH_ROS2=ON \
    -DAIMRT_MUJOCO_SIM_BUILD_TESTS=OFF \
    "$@"

cmake --build build --config Release --target install --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-$(nproc)}"
