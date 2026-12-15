#!/usr/bin/env bats

setup() {
  load test_helper
  PS="${MG_SRC}/script/lint/param_schema.sh"
  CONFIG="${MG_SRC}/config/mask_geometry.param.yaml"
  SCHEMA="${MG_SRC}/schema/mask_geometry.schema.json"
  PF="${MG_SRC}/test/fixtures/param_schema"
}

fx_check() {
  run "${PS}" "${PF}/$1" "${PF}/$2"
  echo "exit=${status}"
  echo "${output}"
}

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

@test "schema: scheduler.* (pipeline_scheduler v0.2.0-rc2 contract §4, §5.1)" {
  bad scheduler.step '""'
  bad scheduler.step 3
  bad scheduler.node '"pipeline_scheduler"'
  bad scheduler.node '"/vision/"'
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

@test "finite: .nan in a finite-marked field fails (exit 1) and names the field" {
  fx_check finite_nan.param.yaml finite_node.schema.json
  [ "${status}" -eq 1 ]
  grep -q 'max_range' <<<"${output}"
}

@test "finite: .inf in a finite-marked field fails (exit 1) and names the field" {
  fx_check finite_inf.param.yaml finite_node.schema.json
  [ "${status}" -eq 1 ]
  grep -q 'max_range' <<<"${output}"
}

@test "finite: -.inf in a finite-marked field fails (exit 1) and names the field" {
  fx_check finite_neg_inf.param.yaml finite_node.schema.json
  [ "${status}" -eq 1 ]
  grep -q 'max_range' <<<"${output}"
}

@test "finite: a finite value in a finite-marked field passes (exit 0)" {
  fx_check finite_ok.param.yaml finite_node.schema.json
  [ "${status}" -eq 0 ]
}

@test "finite: .inf in an unmarked number field still passes (exit 0)" {
  fx_check unmarked_inf.param.yaml finite_node.schema.json
  [ "${status}" -eq 0 ]
}

@test "finite: unmarked fields are not reported when a marked field fails" {
  fx_check finite_nan.param.yaml finite_node.schema.json
  [ "${status}" -eq 1 ]
  ! grep -q 'timeout_sec' <<<"${output}"
}

@test "finite: a huge integer in a finite-marked integer field passes without a traceback" {
  fx_check finite_big_int.param.yaml finite_int_node.schema.json
  [ "${status}" -eq 0 ]
  ! grep -q 'Traceback' <<<"${output}"
}

@test "finite --repo: .inf in a finite-marked field fails (exit 1), names file and field" {
  run "${PS}" --repo "${PF}/repo_nonfinite"
  echo "exit=${status}"; echo "${output}"
  [ "${status}" -eq 1 ]
  grep -q 'finite_node' <<<"${output}"
  grep -q 'max_range' <<<"${output}"
}

@test "scope thresholds are present in the parameter file" {
  python3 - "${CONFIG}" <<'PY'
import sys
import yaml

with open(sys.argv[1]) as f:
    params = yaml.safe_load(f)["/**"]["ros__parameters"]
keys = {"min_valid_points", "max_tilt_deg", "min_centroid_z_m", "max_centroid_z_m", "max_plane_rmse_m"}
assert not keys.difference(params), sorted(keys.difference(params))
PY
}

@test "schema requires each scope threshold with its numeric type" {
  python3 - "${SCHEMA}" <<'PY'
import json
import sys

with open(sys.argv[1]) as f:
    schema = json.load(f)["definitions"]["mask_geometry"]
keys = {"min_valid_points", "max_tilt_deg", "min_centroid_z_m", "max_centroid_z_m", "max_plane_rmse_m"}
assert not keys.difference(schema["required"]), sorted(keys.difference(schema["required"]))
for key in sorted(keys):
    expected = "integer" if key == "min_valid_points" else "number"
    assert schema["properties"][key]["type"] == expected, key
PY
}

@test "schema enforces finite scope limits and physical ranges" {
  bad min_valid_points 0
  bad min_centroid_z_m 0
  bad max_centroid_z_m -1
  bad max_tilt_deg 90.1
  bad max_tilt_deg -0.1
  bad max_plane_rmse_m -0.1
  bad max_plane_rmse_m .inf
}

adaptive_keys() {
  echo ransac_distance_sigma_multiplier ransac_max_distance_m min_mask_span_m min_mask_span_sigma
}

@test "parameter file specifies adaptive distance and physical mask limits" {
  python3 - "${CONFIG}" $(adaptive_keys) <<'PY'
import sys
import yaml

with open(sys.argv[1]) as f:
    params = yaml.safe_load(f)["/**"]["ros__parameters"]
missing = set(sys.argv[2:]).difference(params)
assert not missing, sorted(missing)
PY
}

@test "schema requires numeric adaptive distance and physical mask limits" {
  python3 - "${SCHEMA}" $(adaptive_keys) <<'PY'
import json
import sys

with open(sys.argv[1]) as f:
    schema = json.load(f)["definitions"]["mask_geometry"]
missing = set(sys.argv[2:]).difference(schema["required"])
assert not missing, sorted(missing)
for key in sys.argv[2:]:
    assert schema["properties"][key]["type"] == "number", key
PY
}

@test "schema rejects nonfinite and out-of-range adaptive limits" {
  local key
  for key in $(adaptive_keys) ransac_distance_threshold_m; do
    bad "$key" .inf
    bad "$key" -1.0
  done
  bad ransac_distance_sigma_multiplier 0.0
  bad ransac_max_distance_m 0.0
}
