//! FAILED paths: too few points, size mismatch, invalid params, poor plane fit.
mod common;

use common::*;
use mask_geometry_core::{compute, Geometry, GeometryError};

/// `Geometry` is not `Debug` in the contract, so no `unwrap_err`.
fn expect_err(r: Result<Geometry, GeometryError>) -> GeometryError {
    match r {
        Ok(_) => panic!("expected Err, got Ok"),
        Err(e) => e,
    }
}

/// Test 8: two valid points with min_valid_points = 10.
#[test]
fn too_few_valid_points_reports_found_and_required() {
    let k = intrinsics();
    let p = params(); // min_valid_points = 10
    let depth = flat_depth(W, H, 1.0);
    let mut mask = empty_mask(W, H);
    mask.data[5 * W + 5] = true;
    mask.data[6 * W + 7] = true;

    let err = expect_err(compute(&mask, &depth, &k, &p));
    assert_eq!(err, GeometryError::TooFewValidPoints { found: 2, required: 10 });

    let msg = err.to_string();
    assert!(msg.contains('2') && msg.contains("10"), "message lacks numbers: {msg}");
    let _: &dyn std::error::Error = &err;
}

/// Mask pixels whose depth is invalid do not count toward the minimum.
#[test]
fn invalid_depth_does_not_count_toward_min_valid_points() {
    let k = intrinsics();
    let p = params();
    let mut depth = flat_depth(W, H, 0.0);
    depth.data[0] = 1.0;
    depth.data[1] = 1.0;
    let mask = full_mask(W, H);

    let err = expect_err(compute(&mask, &depth, &k, &p));
    assert_eq!(err, GeometryError::TooFewValidPoints { found: 2, required: 10 });
}

/// Test 9: empty mask.
#[test]
fn empty_mask_reports_zero_found() {
    let k = intrinsics();
    let p = params();
    let err = expect_err(compute(&empty_mask(W, H), &flat_depth(W, H, 1.0), &k, &p));
    assert_eq!(
        err,
        GeometryError::TooFewValidPoints { found: 0, required: p.min_valid_points }
    );
}

/// Test 10: mask and depth sizes differ.
#[test]
fn size_mismatch_is_reported_as_width_height() {
    let k = intrinsics();
    let p = params();
    let err = expect_err(compute(&full_mask(64, 48), &flat_depth(32, 24, 1.0), &k, &p));
    assert_eq!(err, GeometryError::SizeMismatch { mask: (64, 48), depth: (32, 24) });

    // same pixel count, transposed: still a mismatch
    let err = expect_err(compute(&full_mask(48, 64), &flat_depth(64, 48, 1.0), &k, &p));
    assert_eq!(err, GeometryError::SizeMismatch { mask: (48, 64), depth: (64, 48) });
}

/// Test 11: Params::validate rejects bad values; compute surfaces the same error.
#[test]
fn params_validate_rejects_invalid_values() {
    assert_eq!(params().validate(), Ok(()), "baseline params are valid");

    let cases: Vec<(&str, Box<dyn Fn(&mut mask_geometry_core::Params)>)> = vec![
        ("min == max", Box::new(|p| { p.min_depth_m = 1.0; p.max_depth_m = 1.0; })),
        ("min > max", Box::new(|p| { p.min_depth_m = 5.0; p.max_depth_m = 1.0; })),
        ("min < 0", Box::new(|p| p.min_depth_m = -0.1)),
        ("threshold == 0", Box::new(|p| p.ransac_distance_threshold_m = 0.0)),
        ("threshold < 0", Box::new(|p| p.ransac_distance_threshold_m = -0.01)),
        ("iterations == 0", Box::new(|p| p.ransac_max_iterations = 0)),
        ("inlier ratio < 0", Box::new(|p| p.min_inlier_ratio = -0.1)),
        ("inlier ratio > 1", Box::new(|p| p.min_inlier_ratio = 1.1)),
        ("min_valid_points < 3", Box::new(|p| p.min_valid_points = 2)),
    ];
    for (name, mutate) in &cases {
        let mut p = params();
        mutate(&mut p);
        assert!(
            matches!(p.validate(), Err(GeometryError::InvalidParams(_))),
            "{name}: validate should return InvalidParams, got {:?}",
            p.validate()
        );
    }
}

#[test]
fn params_validate_accepts_boundary_values() {
    let mut p = params();
    p.min_depth_m = 0.0;
    p.min_inlier_ratio = 0.0;
    p.min_valid_points = 3;
    p.ransac_max_iterations = 1;
    assert_eq!(p.validate(), Ok(()));
    p.min_inlier_ratio = 1.0;
    assert_eq!(p.validate(), Ok(()));
}

#[test]
fn compute_rejects_invalid_params() {
    let k = intrinsics();
    let mut p = params();
    p.ransac_max_iterations = 0;
    let r = compute(&full_mask(W, H), &flat_depth(W, H, 1.0), &k, &p);
    assert!(
        matches!(r, Err(GeometryError::InvalidParams(_))),
        "expected InvalidParams, got {:?}",
        r.as_ref().err()
    );
}

/// Test 12: randomly scattered depth cannot satisfy min_inlier_ratio = 0.9.
#[test]
fn random_scatter_fails_plane_fit() {
    let k = intrinsics();
    let mut p = params();
    p.min_inlier_ratio = 0.9;
    let mut rng = Rng::new(0x5EED_0012);
    let depth = depth_from_fn(W, H, |_, _| rng.range(0.5, 5.0) as f32);

    let r = compute(&full_mask(W, H), &depth, &k, &p);
    match r {
        Err(GeometryError::PlaneFitFailed(msg)) => assert!(!msg.is_empty()),
        other => panic!("expected PlaneFitFailed, got {:?}", other.err()),
    }
}
