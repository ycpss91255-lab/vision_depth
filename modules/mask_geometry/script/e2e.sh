#!/usr/bin/env bash
set -eo pipefail
verdict=FAIL
trap 'echo "E2E $verdict"' EXIT

root="$(cd "$(dirname "$0")/.." && pwd)"
example="$(realpath "${1:-$root/example}")"
export ROS_DOMAIN_ID=210 ROS_LOCALHOST_ONLY=1
mkdir -p /tmp/mask_geometry_e2e
cd /tmp/mask_geometry_e2e
export ROS_NODE_READY_DIR="$PWD/ready"
rm -f report.txt

echo "building mask_geometry_ros and running the example"
rc=0
timeout --kill-after=5 220 colcon build --paths "$root/core" "$root/ros" --packages-up-to mask_geometry_ros >build.log 2>&1 || rc=$?
if (( rc != 0 )); then
    cat build.log
    echo "colcon build exit code: $rc"
    exit "$rc"
fi
source install/setup.bash
timeout --kill-after=5 65 python3 "$root/script/e2e_launch.py" "$example" "$PWD/report.txt" >launch.log 2>&1 || rc=$?
if (( rc != 0 )); then
    cat launch.log
    echo "launch exit code: $rc"
fi
if [[ -f report.txt ]]; then
    cat report.txt
fi
(( rc == 0 )) || exit "$rc"
verdict=PASS
