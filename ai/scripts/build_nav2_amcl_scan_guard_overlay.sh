#!/usr/bin/env bash
set -eo pipefail

REPOSITORY_URL="https://github.com/ros-navigation/navigation2.git"
UPSTREAM_TAG="1.3.14"
UPSTREAM_COMMIT="58e4019eb149ed4387938d9cd13f38659b86f754"
WORKSPACE_ROOT="${1:-${HOME}/robot_aplus_ws}"
SOURCE_ROOT="${WORKSPACE_ROOT}/nav2-amcl-source-${UPSTREAM_TAG}"
OVERLAY_ROOT="${WORKSPACE_ROOT}/nav2-amcl-scan-guard-overlay"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PATCH_FILE="${REPO_ROOT}/ai/scripts/patches/nav2_amcl_1.3.14_scan_order_guard.patch"

if [[ ! -d "${SOURCE_ROOT}/.git" ]]; then
  git clone --filter=blob:none --no-checkout --depth 1 --branch "${UPSTREAM_TAG}" "${REPOSITORY_URL}" "${SOURCE_ROOT}"
  git -C "${SOURCE_ROOT}" sparse-checkout init --cone
  git -C "${SOURCE_ROOT}" sparse-checkout set nav2_amcl
  git -C "${SOURCE_ROOT}" checkout "${UPSTREAM_TAG}"
fi
actual_commit="$(git -C "${SOURCE_ROOT}" rev-parse HEAD)"
if [[ "${actual_commit}" != "${UPSTREAM_COMMIT}" ]]; then
  echo "unexpected Nav2 source commit: ${actual_commit}" >&2
  exit 2
fi

git -C "${SOURCE_ROOT}" add -N nav2_amcl/include/nav2_amcl/laser_scan_stamp_guard.hpp nav2_amcl/test/test_laser_scan_stamp_guard.cpp 2>/dev/null || true
expected_patch_sha="$(sha256sum "${PATCH_FILE}" | cut -d" " -f1)"
current_patch_sha="$(git -C "${SOURCE_ROOT}" diff --binary -- nav2_amcl | sha256sum | cut -d" " -f1)"
if [[ "${current_patch_sha}" != "${expected_patch_sha}" ]]; then
  if git -C "${SOURCE_ROOT}" diff --quiet -- nav2_amcl && [[ ! -e "${SOURCE_ROOT}/nav2_amcl/include/nav2_amcl/laser_scan_stamp_guard.hpp" ]]; then
    git -C "${SOURCE_ROOT}" apply --check "${PATCH_FILE}"
    git -C "${SOURCE_ROOT}" apply "${PATCH_FILE}"
    git -C "${SOURCE_ROOT}" add -N nav2_amcl/include/nav2_amcl/laser_scan_stamp_guard.hpp nav2_amcl/test/test_laser_scan_stamp_guard.cpp
    current_patch_sha="$(git -C "${SOURCE_ROOT}" diff --binary -- nav2_amcl | sha256sum | cut -d" " -f1)"
  fi
fi
if [[ "${current_patch_sha}" != "${expected_patch_sha}" ]]; then
  echo "AMCL source tree differs from the pinned patch; refusing to overwrite it" >&2
  exit 3
fi

source /opt/ros/jazzy/setup.bash
mkdir -p "${OVERLAY_ROOT}"
cd "${OVERLAY_ROOT}"
colcon build --base-paths "${SOURCE_ROOT}/nav2_amcl" --build-base "${OVERLAY_ROOT}/build" --install-base "${OVERLAY_ROOT}/install" --packages-select nav2_amcl --allow-overriding nav2_amcl --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=ON
colcon test --base-paths "${SOURCE_ROOT}/nav2_amcl" --build-base "${OVERLAY_ROOT}/build" --install-base "${OVERLAY_ROOT}/install" --packages-select nav2_amcl --event-handlers console_direct+
colcon test-result --test-result-base "${OVERLAY_ROOT}/build" --verbose

source "${OVERLAY_ROOT}/install/local_setup.bash"
amcl_library="$(ros2 pkg prefix nav2_amcl)/lib/libamcl_core.so"
patch_sha="$(sha256sum "${PATCH_FILE}" | cut -d" " -f1)"
library_sha="$(sha256sum "${amcl_library}" | cut -d" " -f1)"
printf "AMCL_PREFIX=%s\nAMCL_LIBRARY=%s\nAMCL_LIBRARY_SHA256=%s\nUPSTREAM_COMMIT=%s\nPATCH_SHA256=%s\n" "$(ros2 pkg prefix nav2_amcl)" "${amcl_library}" "${library_sha}" "${UPSTREAM_COMMIT}" "${patch_sha}"
python3 - "${OVERLAY_ROOT}/manifest.json" "${amcl_library}" "${library_sha}" "${patch_sha}" <<'PYTHON'
import json, pathlib, sys
manifest, library, library_sha, patch_sha = sys.argv[1:]
path = pathlib.Path(library)
json.dump({
    "source_repository": "https://github.com/ros-navigation/navigation2.git",
    "source_tag": "1.3.14",
    "source_commit": "58e4019eb149ed4387938d9cd13f38659b86f754",
    "patch_sha256": patch_sha,
    "amcl_library": str(path.resolve()),
    "amcl_library_sha256": library_sha,
    "amcl_library_bytes": path.stat().st_size,
}, open(manifest, "w"), indent=2)
PYTHON
