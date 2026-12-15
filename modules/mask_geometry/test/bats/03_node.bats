#!/usr/bin/env bats

READY_NAME=t.mask_geometry

setup_file() {
  load test_helper
  mg_node_build_once
}

setup() {
  load test_helper
  node_setup 140
  READY_BIN="${NODE_WS}/install/${PKG}/lib/${PKG}/node_ready"
  export ROS_NODE_READY_DIR="${BATS_TEST_TMPDIR}/ready"
  mkdir -p "${ROS_NODE_READY_DIR}"
  READY_FILE="${ROS_NODE_READY_DIR}/${READY_NAME}"
  SLEEP_PID=""
}

teardown() {
  [[ -z "${SLEEP_PID}" ]] || kill -KILL "${SLEEP_PID}" 2>/dev/null || true
  node_teardown
}

require_ready_bin() {
  require_build || return 1
  [[ -x "${READY_BIN}" ]] || { echo "not installed: ${READY_BIN}"; return 1; }
}

proc_starttime() {
  sed 's/.*) //' "/proc/$1/stat" | awk '{print $20}'
}

alive() {
  local st
  st="$(ps -o stat= -p "$1" 2>/dev/null)"
  [[ -n "${st}" && "${st}" != Z* ]]
}

wait_gone() {
  for _ in $(seq 1 40); do
    alive "$1" || return 0
    sleep 0.5
  done
  echo "process $1 still running"
  return 1
}

node_proc_pid() {
  pgrep -f -- "/lib/${PKG}/${NODE_NAME}( |$)" | head -n 1
}

wait_ready() {
  for _ in $(seq 1 30); do
    if ! alive "${NODE_PID}"; then
      echo "node exited early"
      dump_node_log
      return 1
    fi
    timeout --kill-after=5 10 "${READY_BIN}" "${NODE}" >/dev/null 2>&1 && return 0
    sleep 1
  done
  echo "node_ready ${NODE} did not return 0 within 30 s"
  ls -la "${ROS_NODE_READY_DIR}"
  dump_node_log
  return 1
}

@test "colcon builds mask_geometry_ros with executables mask_geometry and node_ready" {
  require_build
  run timeout --kill-after=5 60 ros2 pkg executables "${PKG}"
  echo "${output}"
  [ "${status}" -eq 0 ]
  grep -qx "${PKG} mask_geometry" <<<"${output}"
  grep -qx "${PKG} node_ready" <<<"${output}"
}

@test "install: share/mask_geometry_ros has config/mask_geometry.param.yaml, schema and launch; no planted config" {
  require_build
  local share
  share="$(share_dir)"
  [ -f "${share}/config/mask_geometry.param.yaml" ]
  [ -f "${share}/schema/mask_geometry.schema.json" ]
  [ -f "${share}/launch/mask_geometry.launch.xml" ]
  [ ! -e "${share}/config/shell" ]
  [ ! -e "${share}/config/notes.txt" ]
  [ ! -e "${share}/config/extra.param.yaml" ]
}

@test "node_ready without an argument: exit 2 and a usage text" {
  require_ready_bin
  run timeout --kill-after=5 10 "${READY_BIN}"
  echo "exit=${status} ${output}"
  [ "${status}" -eq 2 ]
  grep -qiE 'usage|用法' <<<"${output}"
}

@test "ros2 launch: node_ready /t/mask_geometry returns 0; the ready file holds PID and start time" {
  require_ready_bin
  start_launch
  wait_ready
  local pid start
  pid="$(node_proc_pid)"
  [ -n "${pid}" ]
  start="$(proc_starttime "${pid}")"
  echo "ready file: [$(cat "${READY_FILE}")] pid [${pid}] start [${start}]"
  [ "$(xargs <"${READY_FILE}")" = "${pid} ${start}" ]
}

@test "repo param file: data ports plus the scheduler endpoints of scheduler.node" {
  local sched
  sched="$(python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["/**"]["ros__parameters"]["scheduler"]["node"])' "$(repo_params)")"
  start_run --params-file "$(repo_params)"
  wait_for_endpoints 4 2
  echo "scheduler.node=${sched}"; echo "subs: ${SUBS}"; echo "pubs: ${PUBS}"
  [ "${SUBS}" = "$(printf '%s\n' \
    "${sched}/step_command: pipeline_scheduler_msgs/msg/StepCommand" \
    "${sched}/wiring: pipeline_scheduler_msgs/msg/Wiring" \
    "/t/mask_geometry/input/frame: vision_interfaces/msg/Frame" \
    "/t/mask_geometry/input/segmentation: vision_interfaces/msg/SegmentationResult" | sort)" ]
  [ "${PUBS}" = "$(printf '%s\n' \
    "${sched}/step_status: pipeline_scheduler_msgs/msg/StepStatus" \
    "/t/mask_geometry/output/geometry: vision_interfaces/msg/ObjectGeometryArray" | sort)" ]
}

@test "missing parameter scheduler.step: non-zero exit naming it" {
  require_build
  local params="${BATS_TEST_TMPDIR}/no_step.param.yaml"
  param_edit "$(repo_params)" "${params}" scheduler.step
  start_run --params-file "${params}"
  local rc=0
  wait "${NODE_PID}" || rc=$?
  dump_node_log
  [ "${rc}" -ne 0 ] && [ "${rc}" -ne 124 ]
  grep -qF scheduler.step "${NODE_LOG}"
}

@test "-p topics.input.frame:=/a renames the frame input" {
  start_run --params-file "$(repo_params)" -p topics.input.frame:=/a
  wait_for_endpoints 2 1
  echo "subs: ${SUBS}"
  grep -qx '/a: vision_interfaces/msg/Frame' <<<"${SUBS}"
  ! grep -q '/t/mask_geometry/input/frame' <<<"${SUBS}"
}

@test "missing parameter centroid_source: non-zero exit naming it; stale ready file removed" {
  require_build
  sleep 300 &
  SLEEP_PID=$!
  echo "${SLEEP_PID} $(proc_starttime "${SLEEP_PID}")" >"${READY_FILE}"
  local params="${BATS_TEST_TMPDIR}/partial.param.yaml"
  param_edit "$(repo_params)" "${params}" centroid_source
  start_run --params-file "${params}"
  local rc=0
  wait "${NODE_PID}" || rc=$?
  dump_node_log
  echo "exit=${rc}"
  [ "${rc}" -ne 0 ] && [ "${rc}" -ne 124 ]
  grep -qF centroid_source "${NODE_LOG}"
  [ ! -e "${READY_FILE}" ] || { echo "stale ready file still there"; false; }
}

@test "invalid parameter value (centroid_source: inliers): non-zero exit naming it" {
  require_build
  local params="${BATS_TEST_TMPDIR}/bad.param.yaml"
  param_edit "$(repo_params)" "${params}" centroid_source '"inliers"'
  start_run --params-file "${params}"
  local rc=0
  wait "${NODE_PID}" || rc=$?
  dump_node_log
  [ "${rc}" -ne 0 ] && [ "${rc}" -ne 124 ]
  grep -qF centroid_source "${NODE_LOG}"
}

@test "SIGINT: the node exits normally and deletes its ready file" {
  require_ready_bin
  start_run --params-file "$(repo_params)"
  wait_ready
  local pid
  pid="$(node_proc_pid)"
  [ -n "${pid}" ]
  [ -e "${READY_FILE}" ]
  kill -INT "${pid}"
  wait_gone "${pid}"
  [ ! -e "${READY_FILE}" ] || { echo "ready file left after SIGINT"; dump_node_log; false; }
}

@test "two SIGINTs in quick succession: the node exits 0 and deletes its ready file" {
  require_ready_bin
  local bin="${NODE_WS}/install/${PKG}/lib/${PKG}/${NODE_NAME}" pid rc=0
  start_node "${bin}" --ros-args -r __ns:=/t --params-file "$(repo_params)"
  wait_ready
  pid="$(pgrep -f -- "^${bin}( |\$)" | head -n 1)"
  [ -n "${pid}" ]
  [ "$(ps -o comm= -p "${pid}")" = "${NODE_NAME}" ] || { echo "pid ${pid} is $(ps -o args= -p "${pid}")"; false; }
  kill -INT "${pid}"
  sleep 0.05
  alive "${pid}" || { echo "node already gone 0.05 s after the first SIGINT"; dump_node_log; false; }
  kill -INT "${pid}"
  wait_gone "${pid}" || { dump_node_log; false; }
  wait "${NODE_PID}" || rc=$?
  NODE_PID=""
  echo "node exit code: ${rc}"
  dump_node_log
  [ "${rc}" -eq 0 ]
  [ ! -e "${READY_FILE}" ] || { echo "ready file left: $(cat "${READY_FILE}")"; false; }
}

check_pre_spin_shutdown() {
  require_ready_bin
  local sig="$1" hook="${BATS_TEST_TMPDIR}/pre_spin_signal.so" gate="${BATS_TEST_TMPDIR}/spin"
  local bin="${NODE_WS}/install/${PKG}/lib/${PKG}/${NODE_NAME}" rc=0
  cc -shared -fPIC -o "${hook}" "${MG_SRC}/test/fixtures/pre_spin_signal.c" -ldl
  start_node env LD_PRELOAD="${hook}" TEST_READY_FILE="${READY_FILE}" TEST_SIGNAL="${sig}" TEST_ALLOW_SPIN="${gate}" \
    "${bin}" --ros-args -r __ns:=/t --params-file "$(repo_params)"
  wait_ready
  for _ in $(seq 1 50); do
    grep -q "raised SIG${sig} before spin" "${NODE_LOG}" && break
    sleep 0.1
  done
  grep -q "raised SIG${sig} before spin" "${NODE_LOG}" || { dump_node_log; false; }
  sleep 1
  touch "${gate}"
  wait_gone "${NODE_PID}" || { dump_node_log; false; }
  wait "${NODE_PID}" || rc=$?
  NODE_PID=""
  echo "node exit code: ${rc}"
  [ "${rc}" -eq 0 ]
  [ ! -e "${READY_FILE}" ]
}

@test "shutdown before spin: SIGINT exits 0 and deletes the ready file" {
  check_pre_spin_shutdown INT
}

@test "shutdown before spin: SIGTERM exits 0 and deletes the ready file" {
  check_pre_spin_shutdown TERM
}
