//! module.toml (pipeline_scheduler doc/contract.md §2) and the repo param
//! file config/mask_geometry.param.yaml agree with each other and with
//! the node (doc/node-spec.md: "port 與 module.toml 一致").
//!
//! module.toml is parsed with the scheduler's own parser
//! (`pipeline_scheduler_contract::ModuleSpec`, pinned commit).
//!
//! Expected ports:
//!   input  frame         vision_interfaces/msg/Frame
//!   input  segmentation  vision_interfaces/msg/SegmentationResult
//!   output geometry      vision_interfaces/msg/ObjectGeometryArray
//! No request parameters.

mod common;

use std::collections::BTreeSet;
use std::fs;

use mask_geometry_core::CentroidSource;
use mask_geometry_ros::params::{core_params, ParamValues};
use pipeline_scheduler_contract::{ModuleSpec, Port};
use serde_yaml::Value;

fn module_spec() -> ModuleSpec {
    let path = common::module_dir().join("module.toml");
    let text = fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    ModuleSpec::from_toml_str(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// `/**` -> `ros__parameters` of the repo param file.
fn ros_parameters() -> Value {
    let path = common::module_dir().join("config/mask_geometry.param.yaml");
    let text = fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let doc: Value =
        serde_yaml::from_str(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    doc["/**"]["ros__parameters"].clone()
}

fn port(name: &str, ty: &str) -> Port {
    Port {
        port: name.to_string(),
        ty: ty.to_string(),
    }
}

/// Keys of the mapping at `v`, or panic naming `what`.
fn keys(v: &Value, what: &str) -> BTreeSet<String> {
    v.as_mapping()
        .unwrap_or_else(|| panic!("{what} is not a mapping: {v:?}"))
        .keys()
        .map(|k| k.as_str().expect("string key").to_string())
        .collect()
}

fn ports(ps: &[Port]) -> BTreeSet<String> {
    ps.iter().map(|p| p.port.clone()).collect()
}

#[test]
fn module_name_is_the_node_name() {
    assert_eq!(module_spec().name, "mask_geometry");
}

#[test]
fn inputs_and_outputs() {
    let m = module_spec();
    let mut inputs = m.inputs.clone();
    inputs.sort_by(|a, b| a.port.cmp(&b.port));
    assert_eq!(
        inputs,
        vec![
            port("frame", "vision_interfaces/msg/Frame"),
            port("segmentation", "vision_interfaces/msg/SegmentationResult"),
        ]
    );
    assert_eq!(
        m.outputs,
        vec![port(
            "geometry",
            "vision_interfaces/msg/ObjectGeometryArray"
        )]
    );
}

#[test]
fn no_request_parameters() {
    assert!(module_spec().request_params.is_empty());
}

#[test]
fn param_file_topics_match_module_ports() {
    let m = module_spec();
    let p = ros_parameters();
    assert_eq!(
        keys(&p["topics"]["input"], "topics.input"),
        ports(&m.inputs)
    );
    assert_eq!(
        keys(&p["topics"]["output"], "topics.output"),
        ports(&m.outputs)
    );
    for i in &m.inputs {
        assert_eq!(
            p["topics"]["input"][i.port.as_str()].as_str(),
            Some(format!("~/input/{}", i.port).as_str()),
            "topics.input.{}",
            i.port
        );
    }
    for o in &m.outputs {
        assert_eq!(
            p["topics"]["output"][o.port.as_str()].as_str(),
            Some(format!("~/output/{}", o.port).as_str()),
            "topics.output.{}",
            o.port
        );
    }
}

#[test]
fn param_file_has_qos_for_every_port() {
    let m = module_spec();
    let p = ros_parameters();
    assert_eq!(keys(&p["qos"]["input"], "qos.input"), ports(&m.inputs));
    assert_eq!(keys(&p["qos"]["output"], "qos.output"), ports(&m.outputs));
    for (dir, ps) in [("input", &m.inputs), ("output", &m.outputs)] {
        for pt in ps.iter() {
            let q = &p["qos"][dir][pt.port.as_str()];
            assert_eq!(
                keys(q, &format!("qos.{dir}.{}", pt.port)),
                ["depth", "durability", "history", "reliability"]
                    .iter()
                    .map(|s| s.to_string())
                    .collect::<BTreeSet<_>>()
            );
        }
    }
}

/// A double parameter: written as a YAML float (`10.0`, not `10`), or ROS
/// loads it as an integer and declaring it as f64 fails.
fn f(p: &Value, k: &str) -> f64 {
    assert!(p[k].is_f64(), "{k} is not a YAML float: {:?}", p[k]);
    p[k].as_f64().expect("float")
}

fn i(p: &Value, k: &str) -> i64 {
    p[k].as_i64()
        .unwrap_or_else(|| panic!("{k} is not an integer: {:?}", p[k]))
}

#[test]
fn param_file_core_parameters_are_complete_and_valid() {
    let p = ros_parameters();
    let values = ParamValues {
        min_depth_m: f(&p, "min_depth_m"),
        max_depth_m: f(&p, "max_depth_m"),
        plane_fit_enabled: p["plane_fit_enabled"]
            .as_bool()
            .expect("plane_fit_enabled bool"),
        min_plane_points: i(&p, "min_plane_points"),
        ransac_distance_threshold_m: f(&p, "ransac_distance_threshold_m"),
        ransac_max_iterations: i(&p, "ransac_max_iterations"),
        ransac_seed: i(&p, "ransac_seed"),
        min_inlier_ratio: f(&p, "min_inlier_ratio"),
        centroid_source: p["centroid_source"]
            .as_str()
            .expect("centroid_source string")
            .to_string(),
    };
    let params = core_params(&values).unwrap_or_else(|e| panic!("repo param file: {e}"));
    // Decision 2026-12-08 B (G1): all_valid is the default.
    assert_eq!(params.centroid_source, CentroidSource::AllValid);
}

#[test]
fn param_file_pairing_max_pending_is_8() {
    // dep-lead 2026-12-09: integer >= 1, repo default 8.
    let p = ros_parameters();
    let v = &p["pairing"]["max_pending"];
    assert!(v.is_i64(), "pairing.max_pending is not an integer: {v:?}");
    assert_eq!(v.as_i64(), Some(8));
}
