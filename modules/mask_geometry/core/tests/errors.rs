//! FAILED paths: too few points, size mismatch, invalid params, poor plane fit.
mod common;

use common::*;
use mask_geometry_core::{compute, Geometry, GeometryError, Params};

/// A named mutation of the baseline params (type aliases keep clippy's
/// `type_complexity` quiet; no behaviour).
type ParamsCase = (&'static str, Box<dyn Fn(&mut Params)>);
type ParamsFnCase = (&'static str, fn(&mut Params));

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
    assert_eq!(
        err,
        GeometryError::TooFewValidPoints {
            found: 2,
            required: 10
        }
    );

    let msg = err.to_string();
    assert!(
        msg.contains('2') && msg.contains("10"),
        "message lacks numbers: {msg}"
    );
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
    assert_eq!(
        err,
        GeometryError::TooFewValidPoints {
            found: 2,
            required: 10
        }
    );
}

/// Test 9: empty mask.
#[test]
fn empty_mask_reports_zero_found() {
    let k = intrinsics();
    let p = params();
    let err = expect_err(compute(&empty_mask(W, H), &flat_depth(W, H, 1.0), &k, &p));
    assert_eq!(
        err,
        GeometryError::TooFewValidPoints {
            found: 0,
            required: p.min_valid_points
        }
    );
}

/// Test 10: mask and depth sizes differ.
#[test]
fn size_mismatch_is_reported_as_width_height() {
    let k = intrinsics();
    let p = params();
    let err = expect_err(compute(
        &full_mask(64, 48),
        &flat_depth(32, 24, 1.0),
        &k,
        &p,
    ));
    assert_eq!(
        err,
        GeometryError::SizeMismatch {
            mask: (64, 48),
            depth: (32, 24)
        }
    );

    // same pixel count, transposed: still a mismatch
    let err = expect_err(compute(
        &full_mask(48, 64),
        &flat_depth(64, 48, 1.0),
        &k,
        &p,
    ));
    assert_eq!(
        err,
        GeometryError::SizeMismatch {
            mask: (48, 64),
            depth: (64, 48)
        }
    );
}

/// Test 11: Params::validate rejects bad values; compute surfaces the same error.
#[test]
fn params_validate_rejects_invalid_values() {
    assert_eq!(params().validate(), Ok(()), "baseline params are valid");

    let cases: Vec<ParamsCase> = vec![
        (
            "min == max",
            Box::new(|p| {
                p.min_depth_m = 1.0;
                p.max_depth_m = 1.0;
            }),
        ),
        (
            "min > max",
            Box::new(|p| {
                p.min_depth_m = 5.0;
                p.max_depth_m = 1.0;
            }),
        ),
        ("min < 0", Box::new(|p| p.min_depth_m = -0.1)),
        (
            "threshold == 0",
            Box::new(|p| p.ransac_distance_threshold_m = 0.0),
        ),
        (
            "threshold < 0",
            Box::new(|p| p.ransac_distance_threshold_m = -0.01),
        ),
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

// ---------- round 2 ----------

/// C: a single-row mask on the z = 1 plane gives exactly collinear points.
#[test]
fn single_row_mask_on_fronto_plane_is_collinear_and_fails() {
    let k = intrinsics();
    let p = params();
    let mask = rect_mask(W, H, 0, 20, W, 21);
    match compute(&mask, &flat_depth(W, H, 1.0), &k, &p) {
        Err(GeometryError::PlaneFitFailed(msg)) => assert!(!msg.is_empty()),
        Err(e) => panic!("expected PlaneFitFailed, got {e:?}"),
        Ok(g) => panic!(
            "expected PlaneFitFailed, got Ok (normal {:?})",
            g.plane.normal
        ),
    }
}

/// C: a single-row mask on a tilted plane: the points lie on one 3D line
/// (plane ∩ the row's viewing plane); f32 depth rounding must not turn that
/// line into an accepted plane.
#[test]
fn single_row_mask_on_tilted_plane_is_collinear_and_fails() {
    let k = intrinsics();
    let p = params();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let mask = rect_mask(W, H, 0, 10, W, 11);
    match compute(&mask, &plane_depth(&k, W, H, n, d), &k, &p) {
        Err(GeometryError::PlaneFitFailed(msg)) => assert!(!msg.is_empty()),
        Err(e) => panic!("expected PlaneFitFailed, got {e:?}"),
        Ok(g) => panic!(
            "expected PlaneFitFailed, got Ok (normal {:?})",
            g.plane.normal
        ),
    }
}

/// C: same for a single column.
#[test]
fn single_column_mask_on_tilted_plane_is_collinear_and_fails() {
    let k = intrinsics();
    let p = params();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let mask = rect_mask(W, H, 40, 0, 41, H);
    match compute(&mask, &plane_depth(&k, W, H, n, d), &k, &p) {
        Err(GeometryError::PlaneFitFailed(msg)) => assert!(!msg.is_empty()),
        Err(e) => panic!("expected PlaneFitFailed, got {e:?}"),
        Ok(g) => panic!(
            "expected PlaneFitFailed, got Ok (normal {:?})",
            g.plane.normal
        ),
    }
}

/// D: NaN in float params is rejected.
#[test]
fn params_validate_rejects_nan() {
    let cases: Vec<ParamsFnCase> = vec![
        ("min_depth_m NaN", |p| p.min_depth_m = f64::NAN),
        ("max_depth_m NaN", |p| p.max_depth_m = f64::NAN),
        ("ransac_distance_threshold_m NaN", |p| {
            p.ransac_distance_threshold_m = f64::NAN
        }),
        ("min_inlier_ratio NaN", |p| p.min_inlier_ratio = f64::NAN),
    ];
    for (name, mutate) in cases {
        let mut p = params();
        mutate(&mut p);
        assert!(
            matches!(p.validate(), Err(GeometryError::InvalidParams(_))),
            "{name}: validate should return InvalidParams, got {:?}",
            p.validate()
        );
    }
}

/// F: with min_inlier_ratio = 0 a result with zero inliers must still be FAILED.
/// A tiny threshold on noisy depth makes the refined plane miss every point
/// (inlier set of the 3-point hypothesis is only its own samples).
/// Invariant over several seeds/thresholds: Ok => inlier_ratio > 0;
/// otherwise PlaneFitFailed.
#[test]
fn zero_inliers_is_failed_even_with_min_inlier_ratio_zero() {
    let k = intrinsics();
    let mut rng = Rng::new(0x5EED_00F0);
    let depth = depth_from_fn(W, H, |_, _| (1.0 + 0.002 * rng.gaussian()) as f32);
    let mask = full_mask(W, H);

    let mut zero_inlier_ok = Vec::new();
    for &thr in &[1e-12, 1e-13, 1e-14, 1e-15] {
        for seed in 0..8u64 {
            let mut p = params();
            p.min_inlier_ratio = 0.0;
            p.ransac_distance_threshold_m = thr;
            p.ransac_seed = seed;
            match compute(&mask, &depth, &k, &p) {
                Ok(g) if g.plane.inlier_ratio > 0.0 => {}
                Ok(_) => zero_inlier_ok.push((thr, seed)),
                Err(GeometryError::PlaneFitFailed(_)) => {}
                Err(e) => panic!("thr {thr}, seed {seed}: unexpected error {e:?}"),
            }
        }
    }
    assert!(
        zero_inlier_ok.is_empty(),
        "Ok with 0 inliers for (threshold, seed): {zero_inlier_ok:?}"
    );
}
