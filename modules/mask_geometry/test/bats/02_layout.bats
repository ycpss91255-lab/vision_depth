#!/usr/bin/env bats

setup() {
  load test_helper
  LAUNCH="${MG_SRC}/launch/mask_geometry.launch.xml"
}

metadata() {
  (cd "${MG_SRC}" && cargo metadata --format-version 1 --no-deps)
}

@test "ros/package.xml: package mask_geometry_ros, ament_cargo, depends on vision_interfaces" {
  python3 - "${MG_SRC}/ros/package.xml" <<'PY'
import sys, xml.etree.ElementTree as ET
r = ET.parse(sys.argv[1]).getroot()
assert r.findtext("name") == "mask_geometry_ros", r.findtext("name")
assert r.findtext("export/build_type") == "ament_cargo"
deps = {e.text for e in r if e.tag in ("depend", "build_depend", "exec_depend")}
assert "vision_interfaces" in deps, deps
PY
}

@test "cargo packages: mask_geometry_core (core/) and mask_geometry_ros (ros/)" {
  metadata | python3 -c '
import json, sys
m = json.load(sys.stdin)
names = sorted(p["name"] for p in m["packages"])
assert names == ["mask_geometry_core", "mask_geometry_ros"], names
'
}

@test "bin targets of mask_geometry_ros: mask_geometry (src/main.rs) and node_ready (src/bin/node_ready.rs)" {
  metadata | python3 -c '
import json, sys
m = json.load(sys.stdin)
p = next(p for p in m["packages"] if p["name"] == "mask_geometry_ros")
bins = {t["name"]: t["src_path"] for t in p["targets"] if "bin" in t["kind"]}
print(bins)
assert set(bins) == {"mask_geometry", "node_ready"}, bins
assert bins["mask_geometry"].endswith("/ros/src/main.rs"), bins
assert bins["node_ready"].endswith("/ros/src/bin/node_ready.rs"), bins
'
}

@test "launch file: pkg, exec, name and both param files" {
  [ -f "${LAUNCH}" ] || { echo "missing ${LAUNCH}"; false; }
  python3 - "${LAUNCH}" <<'PY'
import sys, xml.etree.ElementTree as ET
r = ET.parse(sys.argv[1]).getroot()
args = {a.get("name"): a for a in r.iter("arg")}
assert "deploy_param_file" in args, "no launch argument deploy_param_file"
assert args["deploy_param_file"].get("default") == "", "deploy_param_file default must be empty"
lets = {l.get("name"): l.get("value") for l in r.iter("let")}
nodes = list(r.iter("node"))
assert nodes, "no <node>"
repo = "$(find-pkg-share mask_geometry_ros)/config/mask_geometry.param.yaml"
for n in nodes:
    assert (n.get("pkg"), n.get("exec"), n.get("name")) == \
        ("mask_geometry_ros", "mask_geometry", "mask_geometry"), n.attrib
    froms = [p.get("from") for p in n.iter("param")]
    resolved = [lets.get(f[len("$(var "):-1], f) if f.startswith("$(var ") else f for f in froms]
    assert resolved and resolved[0] == repo, resolved
    if len(resolved) > 1:
        assert resolved[1] == "$(var deploy_param_file)", resolved
    assert not n.get("namespace", "").startswith("/"), "global namespace in launch"
PY
}

@test "ros/share/config/mask_geometry.param.yaml links to the repo param file" {
  local link="${MG_SRC}/ros/share/config/mask_geometry.param.yaml"
  [ -L "${link}" ] || { echo "not a symlink: ${link}"; false; }
  [ "$(readlink "${link}")" = "../../../config/mask_geometry.param.yaml" ]
  [ -f "${link}" ]
}

@test "module.toml exists" {
  [ -f "${MG_SRC}/module.toml" ]
}

@test "pipeline_scheduler is pinned to v0.2.0-rc2 (Dockerfile, ros/Cargo.toml, Cargo.lock)" {
  local want=v0.2.0-rc2 repo="https://github.com/ycpss91255-lab/pipeline_scheduler.git" dep
  run grep -E '^ARG PIPELINE_SCHEDULER_REF=' "${MG_SRC}/Dockerfile"
  echo "Dockerfile: ${output}"
  [ "${output}" = "ARG PIPELINE_SCHEDULER_REF=\"${want}\"" ]
  for dep in pipeline_scheduler_step pipeline_scheduler_contract; do
    run grep -E "^${dep} = " "${MG_SRC}/ros/Cargo.toml"
    echo "ros/Cargo.toml: ${output}"
    [ "${output}" = "${dep} = { git = \"${repo}\", tag = \"${want}\" }" ]
    run grep -A2 -x "name = \"${dep}\"" "${MG_SRC}/Cargo.lock"
    echo "Cargo.lock: ${output}"
    grep -qF "source = \"git+${repo}?tag=${want}#" <<<"${output}"
  done
}
