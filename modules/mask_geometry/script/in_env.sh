#!/usr/bin/env bash
# Runs a command in the module test image with ROS 2 Humble and the pinned
# vision_interfaces install sourced (ros_env::vision_interfaces needs them).
# setup.bash is not `set -u` safe, so it is sourced before `set -u`.
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /opt/vision_interfaces/install/setup.bash
set -euo pipefail
mkdir -p "${HOME}"
exec "$@"
