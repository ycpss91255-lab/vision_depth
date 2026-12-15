PKG=mask_geometry_ros
RT_RUN_NODE=/t/mask_geometry
RT_LAUNCH_NODE=/mask_geometry

rt_setup() {
  source /entrypoint.sh
  set +u
  export ROS_LOCALHOST_ONLY=1
  export ROS_DOMAIN_ID=$((190 + BATS_TEST_NUMBER))
  export ROS_HOME="${BATS_TEST_TMPDIR}/ros_home"
  export ROS_LOG_DIR="${BATS_TEST_TMPDIR}/ros_log"
  export ROS_NODE_READY_DIR="${BATS_TEST_TMPDIR}/ready"
  mkdir -p "${ROS_HOME}" "${ROS_LOG_DIR}" "${ROS_NODE_READY_DIR}"
  NODE_LOG="${BATS_TEST_TMPDIR}/node.log"
  NODE_PID=""
}

rt_teardown() {
  [[ -n "${NODE_PID}" ]] || return 0
  kill -INT -- "-${NODE_PID}" 2>/dev/null || kill -INT "${NODE_PID}" 2>/dev/null || true
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    kill -0 "${NODE_PID}" 2>/dev/null || break
    sleep 0.5
  done
  kill -KILL -- "-${NODE_PID}" 2>/dev/null || kill -KILL "${NODE_PID}" 2>/dev/null || true
  wait 2>/dev/null || true
}

rt_share() {
  timeout --kill-after=5 60 ros2 pkg prefix --share "${PKG}" 2>/dev/null ||
    { echo "${PKG} is not installed in this image"; return 1; }
}

start_node() {
  timeout --signal=INT --kill-after=5 120 "$@" >"${NODE_LOG}" 2>&1 3>&- &
  NODE_PID=$!
}

rt_ready() {
  timeout --kill-after=5 20 ros2 run "${PKG}" node_ready "$1" >/dev/null 2>&1
}

rt_wait_ready() {
  local deadline=$((SECONDS + 60))
  while ((SECONDS < deadline)); do
    if ! kill -0 "${NODE_PID}" 2>/dev/null; then
      echo "node exited early"
      cat "${NODE_LOG}"
      return 1
    fi
    rt_ready "$1" && return 0
    sleep 1
  done
  echo "node_ready $1 did not return 0 within 60 s"
  cat "${NODE_LOG}"
  return 1
}
