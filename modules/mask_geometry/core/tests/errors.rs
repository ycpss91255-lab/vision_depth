mod common;

use common::*;
use mask_geometry_core::{compute, GeometryError, Params};

type ParamsCase = (&'static str, Box<dyn Fn(&mut Params)>);
type ParamsFnCase = (&'static str, fn(&mut Params));

#[test]
fn empty_mask_is_no_valid_depth_with_zero_masked_pixels() {
    let k = intrinsics();
    let p = params();
    let err = expect_err(compute(&empty_mask(W, H), &flat_depth(W, H, 1.0), &k, &p));
    assert_eq!(err, GeometryError::NoValidDepth { masked_pixels: 0 });
    assert!(err.to_string().contains('0'), "message lacks number: {err}");
    let _: &dyn std::error::Error = &err;
}

#[test]
fn all_invalid_depth_is_no_valid_depth_with_masked_pixel_count() {
    let k = intrinsics();
    let p = params();
    let bad = [
        0.0f32,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
        0.05,
        20.0,
    ];
    let mut i = 0;
    let depth = depth_from_fn(W, H, |_, _| {
        i += 1;
        bad[i % bad.len()]
    });
    let mask = rect_mask(W, H, 10, 8, 50, 40);

    let err = expect_err(compute(&mask, &depth, &k, &p));
    assert_eq!(
        err,
        GeometryError::NoValidDepth {
            masked_pixels: 1280
        }
    );
    let msg = err.to_string();
    assert!(msg.contains("1280"), "message lacks the count: {msg}");

    let mut depth = flat_depth(W, H, 0.0);
    depth.data[0] = 1.0;
    let err = expect_err(compute(&mask, &depth, &k, &p));
    assert_eq!(
        err,
        GeometryError::NoValidDepth {
            masked_pixels: 1280
        }
    );
}

#[test]
fn no_valid_depth_is_failed_even_with_plane_fit_disabled() {
    let k = intrinsics();
    let mut p = params();
    p.plane_fit_enabled = false;
    let err = expect_err(compute(&full_mask(W, H), &flat_depth(W, H, 0.0), &k, &p));
    assert_eq!(
        err,
        GeometryError::NoValidDepth {
            masked_pixels: W * H
        }
    );
}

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
        ("min_plane_points < 3", Box::new(|p| p.min_plane_points = 2)),
        (
            "min_plane_points == 0",
            Box::new(|p| p.min_plane_points = 0),
        ),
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
    p.min_plane_points = 3;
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
