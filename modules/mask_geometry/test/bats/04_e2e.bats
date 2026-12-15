#!/usr/bin/env bats

SCHED=/sched_t/pipeline_scheduler
STEP=depth
SKIP_DETAIL='skipped 1 object: A/3: no valid depth point in mask (8 masked pixels)'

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

deploy_params() {
  local f="${BATS_TEST_TMPDIR}/deploy.param.yaml"
  cat >"${f}" <<YAML
/**:
  ros__parameters:
    scheduler:
      step: ${STEP}
      node: ${SCHED}
      wiring:
        enabled: ${1:-true}
YAML
  echo "${f}"
}

start_step_node() {
  start_launch "deploy_param_file:=$(deploy_params "${1:-true}")"
}

client() {
  run timeout --kill-after=5 90 python3 "${CLIENT}" run "${NODE}" "${SCHED}" "$@"
  echo "client $*: exit=${status}"
  echo "${output}"
  [ "${status}" -eq 0 ]
  RESULT="$(tail -n 1 <<<"${output}")"
}

check() {
  python3 - "${RESULT}" "$1" <<'PY'
import json, sys
r = json.loads(sys.argv[1])
STARTED, DONE, FAILED = 1, 2, 3
def states(rid):
    return [s["state"] for s in r["statuses"] if s["request_id"] == rid]
def detail(rid, state):
    return [s["detail"] for s in r["statuses"] if s["request_id"] == rid and s["state"] == state]
ok = eval(sys.argv[2])
if not ok:
    sys.exit("check failed: %s\nresult: %s" % (sys.argv[2], json.dumps(r, indent=1)))
PY
}

geometry_is_wall() {
  python3 - "${RESULT}" "$1" <<'PY'
import json, sys
r = json.loads(sys.argv[1])
arrays = [a for a in r["arrays"] if a["request_id"] == sys.argv[2]]
assert len(arrays) == 1, "want one ObjectGeometryArray for %s, got %s" % (sys.argv[2], r["arrays"])
gs = arrays[0]["geometries"]
assert len(gs) == 1, gs
g = gs[0]
assert (g["prompt_name"], g["instance_id"]) == ("A", 7), g
assert g["n_points"] == 256, g
for got, want in zip(g["centroid"], [0.0, 0.0, 1.5]):
    assert abs(got - want) < 1e-6, ("centroid", g["centroid"])
for got, want in zip(g["coef"], [0.0, 0.0, -1.0, 1.5]):
    assert abs(got - want) < 1e-6, ("coef", g["coef"])
PY
}

@test "ONCE, data first: STARTED -> DONE (empty detail) and the expected geometry" {
  start_step_node
  client "${STEP}" r-ok-1 valid data-first 5
  check 'states("r-ok-1") == [STARTED, DONE]'
  check 'detail("r-ok-1", DONE) == [""]'
  check 'all(s["step"] == "depth" for s in r["statuses"])'
  geometry_is_wall r-ok-1
}

@test "ONCE, command before data: still paired by request_id, DONE and the geometry" {
  start_step_node
  client "${STEP}" r-ok-2 valid cmd-first 5
  check 'states("r-ok-2") == [STARTED, DONE]'
  geometry_is_wall r-ok-2
}

@test "only invalid depth: STARTED -> FAILED with the reason, no array, FAILED log with port" {
  start_step_node
  client "${STEP}" r-bad-1 invalid data-first 5
  check 'states("r-bad-1") == [STARTED, FAILED]'
  check '"A/7" in detail("r-bad-1", FAILED)[0] and "no valid depth" in detail("r-bad-1", FAILED)[0]'
  check 'r["arrays"] == []'
  local line
  line="$(grep 'FAILED' "${NODE_LOG}" | grep 'r-bad-1' || true)"
  echo "FAILED log: [${line}]"
  [ -n "${line}" ] || { dump_node_log; false; }
  grep -q 'output/geometry' <<<"${line}"
}

@test "one object skipped: DONE, detail lists it, the array holds the other" {
  start_step_node
  client "${STEP}" r-part-1 partial data-first 5
  check 'states("r-part-1") == [STARTED, DONE]'
  check "detail(\"r-part-1\", DONE) == [\"${SKIP_DETAIL}\"]"
  check '[g["instance_id"] for a in r["arrays"] for g in a["geometries"]] == [7]'
}

@test "one object skipped (no detail needed): DONE, the array holds the other, the log lists the skipped one" {
  start_step_node
  client "${STEP}" r-part-2 partial data-first 5
  check 'states("r-part-2") == [STARTED, DONE]'
  check '[g["instance_id"] for a in r["arrays"] for g in a["geometries"]] == [7]'
  local line
  line="$(grep -F 'r-part-2' "${NODE_LOG}" | grep -F "${SKIP_DETAIL}" || true)"
  echo "skip log: [${line}]"
  [ -n "${line}" ] || { dump_node_log; false; }
}

@test "no instance: FAILED (no instance), no array" {
  start_step_node
  client "${STEP}" r-empty-1 empty data-first 5
  check 'states("r-empty-1") == [STARTED, FAILED]'
  check '"no instance" in detail("r-empty-1", FAILED)[0]'
  check 'r["arrays"] == []'
}

@test "a command for another step is ignored: no status, no array" {
  start_step_node
  client other_step r-other-1 valid data-first 5
  check 'r["statuses"] == []'
  check 'r["arrays"] == []'
}

@test "data without a command: no array" {
  start_step_node
  client "${STEP}" r-nocmd-1 valid data-only 5
  check 'r["statuses"] == []'
  check 'r["arrays"] == []'
}

@test "skipped_inputs empty: STARTED -> DONE and the geometry, as without the field" {
  start_step_node
  client "${STEP}" r-skip-none-1 valid data-first 5 ""
  check 'states("r-skip-none-1") == [STARTED, DONE]'
  check 'detail("r-skip-none-1", DONE) == [""]'
  geometry_is_wall r-skip-none-1
}

@test "skipped_inputs names a port the step does not have: ignored, DONE and the geometry" {
  start_step_node
  client "${STEP}" r-skip-other-1 valid data-first 5 other_port
  check 'states("r-skip-other-1") == [STARTED, DONE]'
  geometry_is_wall r-skip-other-1
}

@test "skipped_inputs frame, data sent: FAILED naming frame as skipped, no array, FAILED log" {
  start_step_node
  client "${STEP}" r-skip-f-1 valid data-first 5 frame
  check 'states("r-skip-f-1") == [STARTED, FAILED]'
  check '"frame" in detail("r-skip-f-1", FAILED)[0] and "skipped" in detail("r-skip-f-1", FAILED)[0]'
  check '"segmentation" not in detail("r-skip-f-1", FAILED)[0]'
  check 'r["arrays"] == []'
  local line
  line="$(grep 'FAILED' "${NODE_LOG}" | grep 'r-skip-f-1' || true)"
  echo "FAILED log: [${line}]"
  [ -n "${line}" ] || { dump_node_log; false; }
  grep -q 'frame' <<<"${line}"
}

@test "skipped_inputs frame, only segmentation arrives: FAILED within the wait, not after timeout_ms" {
  start_step_node
  client "${STEP}" r-skip-f-2 valid cmd-first-seg-only 5 frame
  check 'states("r-skip-f-2") == [STARTED, FAILED]'
  check '"frame" in detail("r-skip-f-2", FAILED)[0] and "skipped" in detail("r-skip-f-2", FAILED)[0]'
  check 'r["arrays"] == []'
}

@test "skipped_inputs segmentation, only frame arrives: FAILED naming segmentation as skipped" {
  start_step_node
  client "${STEP}" r-skip-s-1 valid cmd-first-frame-only 5 segmentation
  check 'states("r-skip-s-1") == [STARTED, FAILED]'
  check '"segmentation" in detail("r-skip-s-1", FAILED)[0] and "skipped" in detail("r-skip-s-1", FAILED)[0]'
  check '"frame" not in detail("r-skip-s-1", FAILED)[0]'
  check 'r["arrays"] == []'
}

@test "skipped_inputs frame and segmentation, no data: FAILED at once naming both" {
  start_step_node
  client "${STEP}" r-skip-fs-1 valid cmd-only 5 frame,segmentation
  check 'states("r-skip-fs-1") == [STARTED, FAILED]'
  check 'all(p in detail("r-skip-fs-1", FAILED)[0] for p in ("frame", "segmentation", "skipped"))'
  check 'r["arrays"] == []'
}

@test "a skipped request does not disturb the next one: FAILED then DONE" {
  start_step_node
  client "${STEP}" r-skip-f-3 valid data-first 3 frame
  check 'states("r-skip-f-3") == [STARTED, FAILED]'
  client "${STEP}" r-after-skip-1 valid data-first 5
  check 'states("r-after-skip-1") == [STARTED, DONE]'
  geometry_is_wall r-after-skip-1
}

@test "scheduler.wiring.enabled true: a Wiring entry moves output geometry" {
  start_step_node true
  wait_for_endpoints 4 2
  run timeout --kill-after=5 60 python3 "${CLIENT}" wiring "${NODE}" "${SCHED}" "${STEP}" geometry /wired_t/geometry 15
  echo "${output}"
  [ "${status}" -eq 0 ]
  [ "$(tail -n 1 <<<"${output}")" = '{"rewired": true}' ]
}

@test "scheduler.wiring.enabled false: the Wiring entry is ignored" {
  start_step_node false
  wait_for_endpoints 4 2
  run timeout --kill-after=5 60 python3 "${CLIENT}" wiring "${NODE}" "${SCHED}" "${STEP}" geometry /wired_t/geometry 8
  echo "${output}"
  [ "${status}" -eq 0 ]
  [ "$(tail -n 1 <<<"${output}")" = '{"rewired": false}' ]
}
