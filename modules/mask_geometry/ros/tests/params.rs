mod common;

use mask_geometry_core::{CentroidSource, Params};
use mask_geometry_ros::params::{core_params, ParamValues};

fn values() -> ParamValues {
    ParamValues {
        min_depth_m: 0.2,
        max_depth_m: 4.5,
        plane_fit_enabled: false,
        min_valid_points: 1,
        min_centroid_z_m: 0.001,
        max_centroid_z_m: 100.0,
        max_tilt_deg: 80.0,
        max_plane_rmse_m: 1.0,
        min_mask_span_m: 0.0,
        min_mask_span_sigma: 0.0,
        min_plane_points: 25,
        ransac_distance_threshold_m: 0.004,
        ransac_distance_sigma_multiplier: 3.0,
        ransac_max_distance_m: 0.015,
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
            min_valid_points: 1,
            min_centroid_z_m: 0.001,
            max_centroid_z_m: 100.0,
            max_tilt_deg: 80.0,
            max_plane_rmse_m: 1.0,
            min_mask_span_m: 0.0,
            min_mask_span_sigma: 0.0,
            min_plane_points: 25,
            ransac_distance_threshold_m: 0.004,
            ransac_distance_sigma_multiplier: 3.0,
            ransac_max_distance_m: 0.015,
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
    v.max_depth_m = 0.1;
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

#[test]
fn invalid_scope_limits_are_rejected_before_processing() {
    let mut v = values();
    v.min_valid_points = -1;
    expect_err(&v, "min_valid_points");
    v.min_valid_points = 0;
    expect_err(&v, "min_valid_points");
    let mut v = values();
    v.min_centroid_z_m = f64::NAN;
    expect_err(&v, "min_centroid_z_m");
    let mut v = values();
    v.max_centroid_z_m = v.min_centroid_z_m / 2.0;
    expect_err(&v, "max_centroid_z_m");
    let mut v = values();
    v.max_tilt_deg = 91.0;
    expect_err(&v, "max_tilt_deg");
    let mut v = values();
    v.max_plane_rmse_m = f64::INFINITY;
    expect_err(&v, "max_plane_rmse_m");
}

#[test]
fn adaptive_limits_are_finite_and_ordered() {
    let mut v = values();
    v.ransac_max_distance_m = v.ransac_distance_threshold_m;
    core_params(&v).unwrap();
    v.ransac_max_distance_m *= 0.5;
    expect_err(&v, "ransac_max_distance_m");
    for invalid in [0., -1., f64::INFINITY, f64::NAN] {
        let mut v = values();
        v.ransac_distance_sigma_multiplier = invalid;
        expect_err(&v, "ransac_distance_sigma_multiplier");
        let mut v = values();
        v.ransac_max_distance_m = invalid;
        expect_err(&v, "ransac_max_distance_m");
        if invalid != 0. {
            let mut v = values();
            v.min_mask_span_m = invalid;
            expect_err(&v, "min_mask_span_m");
            let mut v = values();
            v.min_mask_span_sigma = invalid;
            expect_err(&v, "min_mask_span_sigma");
        }
    }
}
