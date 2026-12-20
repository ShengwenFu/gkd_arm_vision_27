#!/usr/bin/env bash
# Build the native core before opening the existing MuJoCo window.
set -euo pipefail
cd "$(dirname "$0")"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --parallel 4
export HEAVY_ARM_BACKEND=cpp
export HEAVY_ARM_BUILD="$PWD/build"
cd ../mujoco_scene
exec .venv/bin/python assembly_app.py "$@"
