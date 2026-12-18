#!/usr/bin/env bash
# Build the ROS-free Kalibr native core + Python extensions on macOS natively, using the
# self-contained conda-forge prefix in ./.env (no ROS, no catkin, no container).
#
# Create the prefix once (reproducible recipe: rosfree/deps/environment.yml):
#   conda env create -p ./.env -f rosfree/deps/environment.yml
#   ./build_macos.sh [build-dir]           # default build/macos, installs to <build-dir>/install
# KALIBR_ENV=<prefix> selects another prefix (e.g. $CONDA_PREFIX in CI); JOBS=<n> the parallelism.
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
env_prefix="${KALIBR_ENV:-$root/.env}"
build="${1:-$root/build/macos}"
if [[ ! -x "$env_prefix/bin/python3" ]]; then
  echo "no conda prefix at $env_prefix; create it with:" >&2
  echo "  conda env create -p $env_prefix -f $root/rosfree/deps/environment.yml" >&2
  exit 2
fi
export PATH="$env_prefix/bin:$PATH"
export CMAKE_PREFIX_PATH="$env_prefix"
cmake -S "$root/rosfree/cmake" -B "$build" -GNinja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_COMPILER="$env_prefix/bin/clang" -DCMAKE_CXX_COMPILER="$env_prefix/bin/clang++" \
  -DPython3_EXECUTABLE="$env_prefix/bin/python3" \
  -DBoost_ROOT="$env_prefix" -DBLA_VENDOR=Generic
cmake --build "$build" --target kalibr_rosfree_import_smoke --parallel "${JOBS:-$(sysctl -n hw.ncpu)}"
cmake --install "$build" --prefix "$build/install"

python_version="$("$env_prefix/bin/python3" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
PYTHONPATH="$build/install/lib/python${python_version}/site-packages" "$env_prefix/bin/python3" -c \
  "import rosbags, igraph; from kalibr_rosfree.native_runtime import KalibrBindings; KalibrBindings.load(); print('kalibr-rosfree-native-install-ok')"
