#!/usr/bin/env bash

set -euo pipefail
# Native Linux build of the ROS-free Kalibr (no ROS, no container). Dependencies:
# rosfree/deps/apt-ubuntu-22.04.txt and rosfree/deps/requirements.txt (see rosfree/README.md).

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source_root="$(cd "${script_dir}/../.." && pwd)"
build_dir="${1:-${source_root}/build/rosfree-native}"
install_prefix="${2:-${build_dir}/install}"
parallel_jobs="${KALIBR_ROSFREE_JOBS:-$(getconf _NPROCESSORS_ONLN)}"

cmake \
  -S "${source_root}/rosfree/cmake" \
  -B "${build_dir}" \
  -GNinja \
  -DCMAKE_BUILD_TYPE=Release
cmake --build "${build_dir}" \
  --target kalibr_rosfree_import_smoke \
  --parallel "${parallel_jobs}"
cmake --install "${build_dir}" --prefix "${install_prefix}"

python_version="$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
site_packages="${install_prefix}/lib/python${python_version}/site-packages"
PYTHONPATH="${site_packages}" python3 -c \
  "import rosbags, igraph; from kalibr_rosfree.native_runtime import KalibrBindings; KalibrBindings.load(); print('kalibr-rosfree-native-install-ok')"
