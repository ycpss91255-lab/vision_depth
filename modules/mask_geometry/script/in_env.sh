#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /opt/vision_interfaces/install/setup.bash
source /opt/pipeline_scheduler_msgs/install/setup.bash
set -euo pipefail
mkdir -p "${HOME}"
if [[ -n "${CARGO_TARGET_DIR:-}" ]]; then
    stamp="${CARGO_TARGET_DIR}/.ament_prefix_path"
    if [[ -d "${CARGO_TARGET_DIR}" && "$(cat "${stamp}" 2>/dev/null)" != "${AMENT_PREFIX_PATH}" ]]; then
        cargo clean -q -p rclrs -p ros-env 2>/dev/null || true
    fi
    mkdir -p "${CARGO_TARGET_DIR}"
    printf '%s' "${AMENT_PREFIX_PATH}" > "${stamp}"
fi
exec "$@"
