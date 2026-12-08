#!/usr/bin/env bash
# Runs a command in the module test image with ROS 2 Humble and the pinned
# vision_interfaces and pipeline_scheduler_msgs installs sourced (ros_env
# needs them).
# setup.bash is not `set -u` safe, so it is sourced before `set -u`.
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /opt/vision_interfaces/install/setup.bash
# shellcheck disable=SC1091
source /opt/pipeline_scheduler_msgs/install/setup.bash
set -euo pipefail
mkdir -p "${HOME}"
# rclrs' build script reruns only when ROS_DISTRO changes, not
# AMENT_PREFIX_PATH: a target/ built before an interface package was added
# keeps a link-search list without it (ld: cannot find -l<pkg>__rosidl_*).
# Rebuild rclrs and ros-env when the sourced prefixes changed.
if [[ -n "${CARGO_TARGET_DIR:-}" ]]; then
    stamp="${CARGO_TARGET_DIR}/.ament_prefix_path"
    if [[ -d "${CARGO_TARGET_DIR}" && "$(cat "${stamp}" 2>/dev/null)" != "${AMENT_PREFIX_PATH}" ]]; then
        cargo clean -q -p rclrs -p ros-env 2>/dev/null || true
    fi
    mkdir -p "${CARGO_TARGET_DIR}"
    printf '%s' "${AMENT_PREFIX_PATH}" > "${stamp}"
fi
exec "$@"
