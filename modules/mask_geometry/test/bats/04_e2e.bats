#!/usr/bin/env bats
# End to end: the launched node pairs a Frame and a SegmentationResult by
# request_id and publishes one ObjectGeometryArray (issue #1 第一刀 through
# ROS). Client: test/bats/e2e_client.py (rclpy).
#
#   - Wall at 1.5 m facing the camera (16UC1 1500 mm, fx = fy = 500,
#     principal point at the image centre), a 4x4 instance mask centred on
#     it: one geometry, prompt_name A, instance_id 7, 16 points, centroid
#     (0, 0, 1.5), plane coef (0, 0, -1, 1.5) (normal toward the camera).
#   - Only invalid depth (0 mm): the request FAILS, no message is published
#     (nothing within 5 s), and the node log has a record with FAILED, the
#     request_id and the port output/geometry (doc/node-spec.md 錯誤處理:
#     a failure log names the port and the reason).

setup_file() {
  load test_helper
  mg_node_build_once
}

setup() {
  load test_helper
  node_setup 40
  export ROS_NODE_READY_DIR="${BATS_TEST_TMPDIR}/ready"
  CLIENT="${MG_SRC}/test/bats/e2e_client.py"
}

teardown() {
  node_teardown
}

# client <request_id> <valid|invalid> <timeout s>: sets RESULT (JSON).
client() {
  run timeout --kill-after=5 60 python3 "${CLIENT}" "${NODE}" "$@"
  echo "client $*: exit=${status}"
  echo "${output}"
  [ "${status}" -eq 0 ]
  RESULT="$(tail -n 1 <<<"${output}")"
}

@test "e2e: wall at 1.5 m -> one geometry with the expected centroid, plane and ids" {
  start_launch
  client e2e-ok-1 valid 15
  python3 - "${RESULT}" <<'PY'
import json, math, sys
r = json.loads(sys.argv[1])
assert r["received"], "no ObjectGeometryArray received"
assert r["request_id"] == "e2e-ok-1", r["request_id"]
gs = r["geometries"]
assert len(gs) == 1, gs
g = gs[0]
assert (g["prompt_name"], g["instance_id"]) == ("A", 7), g
assert g["n_points"] == 16, g
for got, want in zip(g["centroid"], [0.0, 0.0, 1.5]):
    assert abs(got - want) < 1e-6, ("centroid", g["centroid"])
for got, want in zip(g["coef"], [0.0, 0.0, -1.0, 1.5]):
    assert abs(got - want) < 1e-6, ("coef", g["coef"])
PY
}

@test "e2e: only invalid depth -> no message, and a FAILED log naming request_id and port" {
  start_launch
  client e2e-bad-1 invalid 5
  python3 -c 'import json,sys; r=json.loads(sys.argv[1]); assert not r["received"], r' "${RESULT}"
  local line
  line="$(grep 'FAILED' "${NODE_LOG}" | grep 'e2e-bad-1' || true)"
  echo "FAILED record: [${line}]"
  [ -n "${line}" ] || { dump_node_log; false; }
  grep -q 'output/geometry' <<<"${line}" || { echo "the FAILED record does not name the port output/geometry"; false; }
  grep -q 'no valid depth' <<<"${line}" || { echo "the FAILED record does not give the reason"; false; }
}
