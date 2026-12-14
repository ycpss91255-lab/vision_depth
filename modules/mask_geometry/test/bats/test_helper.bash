MG_SRC="${MG_SRC:-$(cd "${BATS_TEST_DIRNAME}/../.." && pwd)}"
MG_WS="${MG_WS:-/tmp/mg_ws}"
export MG_SRC MG_WS

PKG=mask_geometry_ros
NODE_NAME=mask_geometry
NODE=/t/mask_geometry
NODE_WS="${MG_WS}/node_ws"
NODE_SRC="${MG_WS}/node_src"

MG_PLANTED_CONFIG=(config/shell/x config/shell/extra.param.yaml config/notes.txt)

source /opt/ros/humble/setup.bash
source /opt/vision_interfaces/install/setup.bash
source /opt/pipeline_scheduler_msgs/install/setup.bash

mg_node_build_once() {
  local ws="${NODE_WS}"
  if [[ ! -f "${ws}/build.status" ]]; then
    local src="${NODE_SRC}" rc=0 f
    rm -rf "${src}"
    mkdir -p "${src}" "${ws}"
    (cd "${MG_SRC}" && tar --exclude=./target --exclude=./.cargo-home -cf - .) | (cd "${src}" && tar -xf -)
    for f in "${MG_PLANTED_CONFIG[@]}"; do
      mkdir -p "$(dirname "${src}/${f}")"
      echo "planted by the spec: must not be installed" >"${src}/${f}"
    done
    (
      cd "${ws}" &&
        CARGO_TARGET_DIR="${ws}/target" COLCON_LOG_PATH="${ws}/log" colcon build \
          --base-paths "${src}" \
          --packages-up-to "${PKG}" \
          --build-base "${ws}/build" \
          --install-base "${ws}/install" \
          --event-handlers console_direct+
    ) >"${ws}/build.log" 2>&1 || rc=$?
    echo "${rc}" >"${ws}/build.status"
  fi
}

require_build() {
  if [[ "$(cat "${NODE_WS}/build.status")" != "0" ]]; then
    echo "colcon build of ${PKG} failed:"
    tail -n 60 "${NODE_WS}/build.log"
    return 1
  fi
  [[ -f "${NODE_WS}/install/setup.bash" ]] || { echo "no install/setup.bash"; return 1; }
}

node_setup() {
  if [[ -f "${NODE_WS}/install/setup.bash" ]]; then
    source "${NODE_WS}/install/setup.bash"
  fi
  NODE_LOG="${BATS_TEST_TMPDIR}/node.log"
  NODE_PID=""
  export ROS_DOMAIN_ID=$(($1 + BATS_TEST_NUMBER))
  export ROS_LOCALHOST_ONLY=1
}

node_teardown() {
  local pid="${NODE_PID}"
  if [[ -n "${pid}" ]]; then
    kill -INT -- "-${pid}" 2>/dev/null || kill -INT "${pid}" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do
      kill -0 "${pid}" 2>/dev/null || break
      sleep 0.5
    done
    kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
  fi
  wait 2>/dev/null || true
  timeout --kill-after=5 30 ros2 daemon stop >/dev/null 2>&1 || true
}

share_dir() {
  timeout --kill-after=5 60 ros2 pkg prefix --share "${PKG}" 2>/dev/null
}

repo_params() {
  local f
  f="$(share_dir)/config/${NODE_NAME}.param.yaml"
  [[ -f "${f}" ]] || { echo "not installed: ${f}" >&2; return 1; }
  echo "${f}"
}

param_edit() {
  python3 -c '
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
root = d["/**"]["ros__parameters"]
*path, last = sys.argv[3].split(".")
chain = [root]
for k in path:
    chain.append(chain[-1].setdefault(k, {}))
if len(sys.argv) > 4:
    chain[-1][last] = yaml.safe_load(sys.argv[4])
else:
    del chain[-1][last]
    for parent, k in reversed(list(zip(chain, path))):
        if parent[k]:
            break
        del parent[k]
yaml.safe_dump(d, open(sys.argv[2], "w"))
' "$@"
}

start_node() {
  timeout --signal=INT --kill-after=5 120 "$@" >"${NODE_LOG}" 2>&1 3>&- &
  NODE_PID=$!
}

start_launch() {
  require_build || return 1
  local wrapper="${BATS_TEST_TMPDIR}/wrap.launch.xml" a args=""
  for a in "$@"; do
    args+="      <arg name=\"${a%%:=*}\" value=\"${a#*:=}\"/>"$'\n'
  done
  cat >"${wrapper}" <<XML
<launch>
  <group>
    <push-ros-namespace namespace="t"/>
    <include file="\$(find-pkg-share ${PKG})/launch/${NODE_NAME}.launch.xml">
${args}    </include>
  </group>
</launch>
XML
  start_node ros2 launch "${wrapper}"
}

start_run() {
  require_build || return 1
  start_node ros2 run "${PKG}" "${NODE_NAME}" --ros-args -r __ns:=/t "$@"
}

dump_node_log() {
  echo "node log:"
  cat "${NODE_LOG}"
}

node_topics() {
  local section="$1" info="$2"
  awk -v want="  ${section}:" '
    /^  [A-Z][A-Za-z ]*:$/ { insec = ($0 == want); next }
    insec && /^    \// { sub(/^ +/, ""); print }
  ' <<<"${info}" | grep -vE '^/(parameter_events|rosout):' | sort
}

wait_for_endpoints() {
  local info="" deadline=$((SECONDS + 30))
  SUBS="" PUBS=""
  while ((SECONDS < deadline)); do
    if ! kill -0 "${NODE_PID}" 2>/dev/null; then
      echo "node exited early"
      dump_node_log
      return 1
    fi
    info="$(timeout --kill-after=2 10 ros2 node info --no-daemon --spin-time 1 "${NODE}" 2>/dev/null)" || true
    SUBS="$(node_topics Subscribers "${info}")"
    PUBS="$(node_topics Publishers "${info}")"
    if [[ "$(grep -c . <<<"${SUBS}")" -ge "$1" && "$(grep -c . <<<"${PUBS}")" -ge "$2" ]]; then
      return 0
    fi
    sleep 1
  done
  echo "timed out waiting for ${NODE} endpoints; last info:"
  echo "${info}"
  dump_node_log
  return 1
}
