#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_root="$(mktemp -d "${TMPDIR:-/tmp}/tscm-headless-contract.XXXXXX")"

cmake \
  -S "${repo_root}" \
  -B "${build_root}" \
  -DTSCM_BUILD_GUI=OFF \
  -DCMAKE_DISABLE_FIND_PACKAGE_Qt5Widgets=TRUE \
  -DBUILD_TESTING=ON

cmake --build "${build_root}" --parallel 4 \
  --target TSCM_Calib test_calibration_options test_multi_calib_pose test_calibration_solver
(
  cd "${build_root}"
  ctest --output-on-failure
)

binary="${build_root}/TSCM_Calib"
if command -v otool >/dev/null 2>&1; then
  if otool -L "${binary}" | grep -Eq 'Qt(5|6)'; then
    echo "headless TSCM must not link Qt" >&2
    exit 1
  fi
elif command -v ldd >/dev/null 2>&1; then
  if ldd "${binary}" | grep -Eq 'Qt(5|6)'; then
    echo "headless TSCM must not link Qt" >&2
    exit 1
  fi
fi

echo "headless TSCM build contract passed: ${binary}"
