#!/usr/bin/env bats
# Names and files of node mask_geometry (template README "從範本建立 node
# repo" step 3; coordinator: package / crate names unique system-wide).
#
#   - ROS package and ros crate: mask_geometry_ros (ros/package.xml,
#     ros/Cargo.toml); core crate: mask_geometry_core.
#   - Executables (bin targets of the ros crate): mask_geometry
#     (ros/src/main.rs) and node_ready (ros/src/bin/node_ready.rs).
#   - launch/mask_geometry.launch.xml: every <node> is pkg mask_geometry_ros,
#     exec mask_geometry, name mask_geometry; it loads
#     $(find-pkg-share mask_geometry_ros)/config/mask_geometry.param.yaml
#     and, after it, the optional launch argument deploy_param_file.
#   - ros/share/config/mask_geometry.param.yaml is a symlink to
#     ../../../config/mask_geometry.param.yaml (installed by ament-build).
#   - module.toml exists (its content: ros/tests/module_contract.rs).
# Text checks only; 03_node.bats builds and runs the node.

setup() {
  load test_helper
  LAUNCH="${MG_SRC}/launch/mask_geometry.launch.xml"
}

# cargo metadata of the module workspace.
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
