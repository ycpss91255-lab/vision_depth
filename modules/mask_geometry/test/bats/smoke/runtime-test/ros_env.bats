#!/usr/bin/env bats

has_file() {
  local path
  for path in "$@"; do
    [ -f "${path}" ] && return 0
  done
  return 1
}

@test "runtime: every ros-env package has its C typesupport library" {
  local package lib missing=0
  local packages="${BATS_TEST_DIRNAME}/ros-env-packages"
  [ -s "${packages}" ] || { echo "missing or empty ros-env package list"; return 1; }
  grep -qx vision_interfaces "${packages}"
  grep -qx pipeline_scheduler_msgs "${packages}"
  shopt -s globstar
  while read -r package; do
    lib="lib${package}__rosidl_typesupport_c.so"
    has_file "/opt/ros/${ROS_DISTRO}/lib/${lib}" /opt/{vision_interfaces,pipeline_scheduler_msgs,app}/install/**/lib/"${lib}" && continue
    echo "missing ${lib}"
    missing=1
  done < "${packages}"
  [ "${missing}" -eq 0 ]
}
