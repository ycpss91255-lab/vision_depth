#!/usr/bin/env bats
# Parameter / topic layers of mask_geometry (doc/node-spec.md "topic 名稱覆蓋"
# and "參數分層"), adapted from the template's 05_topic_override and
# 07_param_layers_qos:
#   - only `-r ~/input/frame:=/b`: the remap applies (parameter keeps its
#     default ~/input/frame);
#   - `-p topics.input.frame:=/a` and `-r ~/input/frame:=/b`: -p wins (/a);
#   - launch argument deploy_param_file: the deployment param file is loaded
#     after the repo one and wins (topics.input.frame: /cam1/frame).

setup_file() {
  load test_helper
  mg_node_build_once
}

setup() {
  load test_helper
  node_setup 60
  export ROS_NODE_READY_DIR="${BATS_TEST_TMPDIR}/ready"
}

teardown() {
  node_teardown
}

@test "-r ~/input/frame:=/b alone: the frame input is /b" {
  start_run --params-file "$(repo_params)" -r '~/input/frame:=/b'
  wait_for_endpoints 2 1
  echo "subs: ${SUBS}"
  grep -qx '/b: vision_interfaces/msg/Frame' <<<"${SUBS}"
  grep -qx '/t/mask_geometry/input/segmentation: vision_interfaces/msg/SegmentationResult' <<<"${SUBS}"
}

@test "-p topics.input.frame:=/a with -r ~/input/frame:=/b: -p wins (/a)" {
  start_run --params-file "$(repo_params)" -p topics.input.frame:=/a -r '~/input/frame:=/b'
  wait_for_endpoints 2 1
  echo "subs: ${SUBS}"
  grep -qx '/a: vision_interfaces/msg/Frame' <<<"${SUBS}"
  ! grep -q '^/b:' <<<"${SUBS}"
}

@test "launch deploy_param_file overrides the repo param file" {
  local deploy="${BATS_TEST_TMPDIR}/deploy.param.yaml"
  cat >"${deploy}" <<'YAML'
/**:
  ros__parameters:
    topics:
      input:
        frame: /cam1/frame
YAML
  start_launch "deploy_param_file:=${deploy}"
  wait_for_endpoints 2 1
  echo "subs: ${SUBS}"
  grep -qx '/cam1/frame: vision_interfaces/msg/Frame' <<<"${SUBS}"
  ! grep -q '/t/mask_geometry/input/frame' <<<"${SUBS}"
  # The rest still comes from the repo param file.
  grep -qx '/t/mask_geometry/input/segmentation: vision_interfaces/msg/SegmentationResult' <<<"${SUBS}"
}

@test "-p beats the deployment param file: deploy /cam1/frame, -p /a -> /a" {
  local deploy="${BATS_TEST_TMPDIR}/deploy.param.yaml"
  cat >"${deploy}" <<'YAML'
/**:
  ros__parameters:
    topics:
      input:
        frame: /cam1/frame
YAML
  # Layers as launch passes them (repo file, then deployment file), plus -p.
  start_run --params-file "$(repo_params)" --params-file "${deploy}" -p topics.input.frame:=/a
  wait_for_endpoints 2 1
  echo "subs: ${SUBS}"
  grep -qx '/a: vision_interfaces/msg/Frame' <<<"${SUBS}"
  ! grep -q '^/cam1/frame:' <<<"${SUBS}"
}
