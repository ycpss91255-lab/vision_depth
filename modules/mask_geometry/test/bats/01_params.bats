#!/usr/bin/env bats
# Parameters of node mask_geometry (doc/node-spec.md "參數"; issue #1
# 共同規範: defaults only in config/<node>.param.yaml, validated by a schema).
#
#   - config/mask_geometry.param.yaml passes schema/mask_geometry.schema.json
#     (script/lint/param_schema.sh, copied from the template).
#   - The schema requires every core parameter, the topics and the QoS of
#     each port, and rejects bad values and unknown keys.
#   - No parameter default in code (script/lint/param_no_default.sh over
#     core/ and ros/).
#   - The core crate depends on nothing from ROS (doc/node-spec.md
#     "核心與外層").

setup() {
  load test_helper
  PS="${MG_SRC}/script/lint/param_schema.sh"
  CONFIG="${MG_SRC}/config/mask_geometry.param.yaml"
  SCHEMA="${MG_SRC}/schema/mask_geometry.schema.json"
}

# bad <dotted.name> [<yaml value>]: a copy of the repo param file with one
# parameter changed (or removed); the schema must reject it, naming the key.
bad() {
  local out="${BATS_TEST_TMPDIR}/bad.param.yaml"
  param_edit "${CONFIG}" "${out}" "$@"
  run "${PS}" "${out}" "${SCHEMA}"
  echo "$*: exit=${status}"
  echo "${output}"
  [ "${status}" -eq 1 ]
}

@test "the repo param file and schema exist (node name mask_geometry)" {
  [ -f "${CONFIG}" ] || { echo "missing ${CONFIG}"; false; }
  [ -f "${SCHEMA}" ] || { echo "missing ${SCHEMA}"; false; }
}

@test "param_schema.sh --repo: every config/*.param.yaml passes its schema" {
  run "${PS}" --repo "${MG_SRC}"
  echo "exit=${status}"; echo "${output}"
  [ "${status}" -eq 0 ]
  ! grep -q 'no config/\*.param.yaml to check' <<<"${output}"
}

@test "schema: each core parameter is required" {
  local k
  for k in min_depth_m max_depth_m plane_fit_enabled min_plane_points \
    ransac_distance_threshold_m ransac_max_iterations ransac_seed \
    min_inlier_ratio centroid_source scheduler.step scheduler.node \
    scheduler.wiring.enabled scheduler.input_buffer; do
    bad "${k}"
    grep -qE "${k%%.*}|${k##*.}" <<<"${output}" || { echo "missing ${k} not named"; false; }
  done
}

@test "schema: topics and QoS of each port are required" {
  local k
  for k in topics.input.frame topics.input.segmentation topics.output.geometry \
    qos.input.frame.reliability qos.input.segmentation.depth \
    qos.output.geometry.durability qos.output.geometry.history; do
    bad "${k}"
  done
}

@test "schema: centroid_source is all_valid or plane_inliers" {
  bad centroid_source '"AllValid"'
  grep -q centroid_source <<<"${output}"
  bad centroid_source '"inliers"'
  local out="${BATS_TEST_TMPDIR}/ok.param.yaml"
  param_edit "${CONFIG}" "${out}" centroid_source '"plane_inliers"'
  run "${PS}" "${out}" "${SCHEMA}"
  echo "plane_inliers: exit=${status} ${output}"
  [ "${status}" -eq 0 ]
}

@test "schema: types and ranges of the core parameters" {
  bad min_depth_m -0.1
  bad min_depth_m '"0.1"'
  bad plane_fit_enabled '"yes"'
  bad min_plane_points 2
  bad min_plane_points 10.5
  bad ransac_distance_threshold_m 0.0
  bad ransac_max_iterations 0
  bad ransac_seed -1
  bad min_inlier_ratio 1.5
  bad min_inlier_ratio -0.1
}

@test "schema: scheduler.* (pipeline_scheduler v0.1.1 contract §4, §5.1)" {
  bad scheduler.step '""'
  bad scheduler.step 3
  bad scheduler.node '"pipeline_scheduler"'     # not absolute
  bad scheduler.node '"/vision/"'               # ends with /
  bad scheduler.node '"/"'
  bad scheduler.wiring.enabled '"true"'
  bad scheduler.wiring.enabled 1
  bad scheduler.input_buffer 0
  bad scheduler.input_buffer 2.5
  bad scheduler.input_buffer '"8"'
  bad scheduler.extra 1
  local out="${BATS_TEST_TMPDIR}/ok.param.yaml"
  param_edit "${CONFIG}" "${out}" scheduler.node '"/vision/pipeline_scheduler"'
  run "${PS}" "${out}" "${SCHEMA}"
  echo "nested scheduler.node: exit=${status} ${output}"
  [ "${status}" -eq 0 ]
}

@test "schema: the old pairing.max_pending is gone (scheduler.input_buffer replaces it)" {
  bad pairing.max_pending 8
}

@test "schema: unknown keys are rejected (top level and inside ros__parameters)" {
  bad typo_param 1
  grep -q typo_param <<<"${output}"
  bad topics.input.extra '"~/input/extra"'
}

@test "schema: QoS values are restricted" {
  bad qos.input.frame.reliability '"sometimes"'
  bad qos.output.geometry.depth 0
}

@test "no parameter default in code (param_no_default.sh core ros)" {
  run sh "${MG_SRC}/script/lint/param_no_default.sh" "${MG_SRC}/core" "${MG_SRC}/ros"
  echo "exit=${status}"; echo "${output}"
  [ "${status}" -eq 0 ]
}

@test "the core crate depends on nothing from ROS" {
  local names
  names="$(cd "${MG_SRC}" && cargo tree -p mask_geometry_core \
    --edges normal,build,dev --target all --prefix none --format '{p}' | awk '{print $1}' | sort -u)"
  echo "${names}"
  [ -n "${names}" ]
  ! grep -E '^(rclrs|rcl|rcl_[a-z0-9_]+|rmw|rmw_[a-z0-9_]+|rosidl_[a-z0-9_]+|ros-env|ros_env|builtin_interfaces|[a-z0-9_]+_msgs|[a-z0-9_]+_interfaces)$' <<<"${names}"
}
