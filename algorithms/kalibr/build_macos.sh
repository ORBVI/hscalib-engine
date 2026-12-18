#!/usr/bin/env bash
# Build the ROS-free Kalibr native core + Python extensions on macOS using the
# self-contained conda-forge prefix in ./.env (no ROS, no catkin, no Docker).
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
env_prefix="${KALIBR_ENV:-$root/.env}"
build="${1:-$root/build/macos}"
export PATH="$env_prefix/bin:$PATH"
export CMAKE_PREFIX_PATH="$env_prefix"
cmake -S "$root/rosfree/cmake" -B "$build" -GNinja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_COMPILER="$env_prefix/bin/clang" -DCMAKE_CXX_COMPILER="$env_prefix/bin/clang++" \
  -DPython3_EXECUTABLE="$env_prefix/bin/python3" \
  -DBoost_ROOT="$env_prefix" -DBLA_VENDOR=Generic
cmake --build "$build" --target kalibr_rosfree_import_smoke --parallel "${JOBS:-$(sysctl -n hw.ncpu)}"
cmake --install "$build" --prefix "$build/install"
