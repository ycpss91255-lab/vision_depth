//! Merged ROS parameters -> core `Params` (no ROS context needed).
//!
//! Interface under test (`mask_geometry_ros::params`):
//!   - `ParamValues`: the merged parameter values as ROS reads them (f64,
//!     bool, i64, String), one pub field per parameter, named as in
//!     config/mask_geometry.param.yaml:
//!     min_depth_m, max_depth_m, plane_fit_enabled, min_plane_points,
//!     ransac_distance_threshold_m, ransac_max_iterations, ransac_seed,
//!     min_inlier_ratio, centroid_source.
//!   - `core_params(&ParamValues) -> Result<mask_geometry_core::Params,
//!     ParamError>`; `ParamError: Display` names the offending parameter
//!     (startup then exits non-zero with that text, doc/node-spec.md
//!     "錯誤處理").
//!   - centroid_source: "all_valid" | "plane_inliers" (exact, lower case).
//!   - Integers must fit the core type (no negative counts or seed).
//!   - Every range rule of `Params::validate` also applies here.

mod common;

use mask_geometry_core::{CentroidSource, Params};
use mask_geometry_ros::params::{core_params, ParamValues};

fn values() -> ParamValues {
    ParamValues {
        min_depth_m: 0.2,
        max_depth_m: 4.5,
        plane_fit_enabled: false,
        min_plane_points: 25,
        ransac_distance_threshold_m: 0.004,
        ransac_max_iterations: 150,
        ransac_seed: 7,
        min_inlier_ratio: 0.6,
        centroid_source: "plane_inliers".to_string(),
    }
}

fn expect_err(v: &ParamValues, param: &str) -> String {
    match core_params(v) {
        Ok(p) => panic!("expected an error naming {param}, got Ok({p:?})"),
        Err(e) => {
            let msg = e.to_string();
            assert!(msg.contains(param), "error [{msg}] does not name {param}");
            msg
        }
    }
}

#[test]
fn every_field_reaches_the_core_params() {
    let p = core_params(&values()).expect("valid values");
    assert_eq!(
        p,
        Params {
            min_depth_m: 0.2,
            max_depth_m: 4.5,
            plane_fit_enabled: false,
            min_plane_points: 25,
            ransac_distance_threshold_m: 0.004,
            ransac_max_iterations: 150,
            ransac_seed: 7,
            min_inlier_ratio: 0.6,
            centroid_source: CentroidSource::PlaneInliers,
        }
    );
}

#[test]
fn centroid_source_all_valid() {
    let mut v = values();
    v.centroid_source = "all_valid".to_string();
    assert_eq!(
        core_params(&v).expect("valid").centroid_source,
        CentroidSource::AllValid
    );
}

#[test]
fn centroid_source_other_strings_are_rejected_and_named() {
    for bad in [
        "",
        "AllValid",
        "all-valid",
        "ALL_VALID",
        "inliers",
        " all_valid",
    ] {
        let mut v = values();
        v.centroid_source = bad.to_string();
        let msg = expect_err(&v, "centroid_source");
        assert!(
            msg.contains(&format!("'{bad}'")) || msg.contains(&format!("\"{bad}\"")),
            "error [{msg}] does not quote the bad value [{bad}]"
        );
    }
}

#[test]
fn negative_integers_are_rejected_and_named() {
    let mut v = values();
    v.min_plane_points = -1;
    expect_err(&v, "min_plane_points");

    let mut v = values();
    v.ransac_max_iterations = -5;
    expect_err(&v, "ransac_max_iterations");

    let mut v = values();
    v.ransac_seed = -1;
    expect_err(&v, "ransac_seed");
}

#[test]
fn large_seed_is_kept() {
    let mut v = values();
    v.ransac_seed = i64::MAX;
    assert_eq!(core_params(&v).expect("valid").ransac_seed, i64::MAX as u64);
}

#[test]
fn core_range_rules_apply_and_name_the_parameter() {
    let mut v = values();
    v.max_depth_m = 0.1; // < min_depth_m
    expect_err(&v, "max_depth_m");

    let mut v = values();
    v.min_depth_m = f64::NAN;
    expect_err(&v, "min_depth_m");

    let mut v = values();
    v.min_plane_points = 2;
    expect_err(&v, "min_plane_points");

    let mut v = values();
    v.ransac_distance_threshold_m = 0.0;
    expect_err(&v, "ransac_distance_threshold_m");

    let mut v = values();
    v.ransac_max_iterations = 0;
    expect_err(&v, "ransac_max_iterations");

    let mut v = values();
    v.min_inlier_ratio = 1.5;
    expect_err(&v, "min_inlier_ratio");
}
