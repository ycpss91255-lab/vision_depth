# Shared helpers for the mask_geometry node specs (adapted from the
# ros_node-rs template's test/bats/unit/{test_helper,node_helper}.bash,
# renamed to node mask_geometry / ROS package mask_geometry_ros).
#
# Runs inside the module test image (`just test`), with the module
# directory mounted at MG_SRC. Everything a build writes (colcon
# build/install/log) goes to the scratch dir MG_WS inside the container.

MG_SRC="${MG_SRC:-$(cd "${BATS_TEST_DIRNAME}/../.." && pwd)}"
MG_WS="${MG_WS:-/tmp/mg_ws}"
export MG_SRC MG_WS

PKG=mask_geometry_ros
NODE_NAME=mask_geometry
NODE=/t/mask_geometry
NODE_WS="${MG_WS}/node_ws"
NODE_SRC="${MG_WS}/node_src"

# Files planted in the build copy (as in the template): only top-level
# config/*.param.yaml may be installed to share/<pkg>/config/.
MG_PLANTED_CONFIG=(config/shell/x config/shell/extra.param.yaml config/notes.txt)

# ROS + the pinned vision_interfaces install of the image.
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /opt/vision_interfaces/install/setup.bash
# shellcheck disable=SC1091
source /opt/pipeline_scheduler_msgs/install/setup.bash

# colcon build a copy of the module once per container run (the package
# and what it depends on); records exit status and log.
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

# Fail the test (with the build log) unless colcon built the package.
require_build() {
  if [[ "$(cat "${NODE_WS}/build.status")" != "0" ]]; then
    echo "colcon build of ${PKG} failed:"
    tail -n 60 "${NODE_WS}/build.log"
    return 1
  fi
  [[ -f "${NODE_WS}/install/setup.bash" ]] || { echo "no install/setup.bash"; return 1; }
}

# Call from setup(): sources the install, sets the per-test node state.
# <domain base>: ROS_DOMAIN_ID = base + test number (one base per file).
node_setup() {
  if [[ -f "${NODE_WS}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${NODE_WS}/install/setup.bash"
  fi
  NODE_LOG="${BATS_TEST_TMPDIR}/node.log"
  NODE_PID=""
  export ROS_DOMAIN_ID=$(($1 + BATS_TEST_NUMBER))
  export ROS_LOCALHOST_ONLY=1
}

# Call from teardown().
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
  ros2 daemon stop >/dev/null 2>&1 || true
}

# share/<pkg> of the colcon install.
share_dir() {
  ros2 pkg prefix --share "${PKG}" 2>/dev/null
}

# Installed repo param file (fails if missing).
repo_params() {
  local f
  f="$(share_dir)/config/${NODE_NAME}.param.yaml"
  [[ -f "${f}" ]] || { echo "not installed: ${f}" >&2; return 1; }
  echo "${f}"
}

# param_edit <in> <out> <dotted.name> [<yaml value>]: copy a param file with
# one parameter set to the value, or removed when no value is given (parent
# maps left empty are removed too: rcl rejects an empty map).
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

# start_node <cmd...>: run cmd under timeout (own process group), in the
# background.
start_node() {
  timeout --signal=INT --kill-after=5 120 "$@" >"${NODE_LOG}" 2>&1 3>&- &
  NODE_PID=$!
}

# start_launch [<name>:=<value>...]: `ros2 launch` the installed
# mask_geometry.launch.xml pushed into namespace /t.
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

# start_run <ros args...>: `ros2 run mask_geometry_ros mask_geometry` in
# namespace /t.
start_run() {
  require_build || return 1
  start_node ros2 run "${PKG}" "${NODE_NAME}" --ros-args -r __ns:=/t "$@"
}

dump_node_log() {
  echo "node log:"
  cat "${NODE_LOG}"
}

# Topics listed under "<section>:" of `ros2 node info`, minus the ones
# every node has.
node_topics() {
  local section="$1" info="$2"
  awk -v want="  ${section}:" '
    /^  [A-Z][A-Za-z ]*:$/ { insec = ($0 == want); next }
    insec && /^    \// { sub(/^ +/, ""); print }
  ' <<<"${info}" | grep -vE '^/(parameter_events|rosout):' | sort
}

# wait_for_endpoints <n subs> <n pubs>: poll `ros2 node info` (~30 s) until
# the node shows that many subscribers and publishers of its own. Sets SUBS
# and PUBS ("<topic>: <type>" lines).
wait_for_endpoints() {
  local info=""
  SUBS="" PUBS=""
  for _ in $(seq 1 15); do
    if ! kill -0 "${NODE_PID}" 2>/dev/null; then
      echo "node exited early"
      dump_node_log
      return 1
    fi
    info="$(ros2 node info --no-daemon --spin-time 1 "${NODE}" 2>/dev/null)" || true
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
