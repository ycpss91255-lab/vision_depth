#!/usr/bin/env bash
set -eo pipefail
trap 'if (( $? == 0 )); then echo "E2E PASS"; else echo "E2E FAIL"; fi' EXIT

root="$(cd "$(dirname "$0")/.." && pwd)"
example="$(realpath "${1:-$root/example}")"
export ROS_DOMAIN_ID=210 ROS_LOCALHOST_ONLY=1
mkdir -p /tmp/mask_geometry_e2e
cd /tmp/mask_geometry_e2e
export ROS_NODE_READY_DIR="$PWD/ready"
timeout --kill-after=5 220 colcon build --paths "$root/core" "$root/ros" --packages-up-to mask_geometry_ros
source install/setup.bash
timeout --kill-after=5 65 python3 "$root/script/e2e_launch.py" "$example"
