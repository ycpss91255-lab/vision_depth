//! Round 2 (A, B): malformed inputs are reported as errors, never panics.
mod common;

use common::*;
use mask_geometry_core::{compute, Geometry, GeometryError, Intrinsics};

/// A named mutation of the baseline intrinsics (alias only for clippy's
/// `type_complexity`).
type IntrinsicsCase = (&'static str, fn(&mut Intrinsics));

fn expect_err(r: Result<Geometry, GeometryError>) -> GeometryError {
    match r {
        Ok(_) => panic!("expected Err, got Ok"),
        Err(e) => e,
    }
}

// ---------- A: data length vs width*height ----------

#[test]
fn mask_data_shorter_than_width_times_height_is_reported() {
    let k = intrinsics();
    let p = params();
    let mut mask = full_mask(W, H);
    mask.data.truncate(W * H - 72);
    let err = expect_err(compute(&mask, &flat_depth(W, H, 1.0), &k, &p));
    assert_eq!(
        err,
        GeometryError::DataLengthMismatch {
            which: "mask",
            expected: W * H,
            actual: W * H - 72
        }
    );
    let msg = err.to_string();
    assert!(
        msg.contains("3072") && msg.contains("3000"),
        "message lacks numbers: {msg}"
    );
}

#[test]
fn mask_data_longer_than_width_times_height_is_reported() {
    let k = intrinsics();
    let p = params();
    let mut mask = full_mask(W, H);
    mask.data.push(true);
    let err = expect_err(compute(&mask, &flat_depth(W, H, 1.0), &k, &p));
    assert_eq!(
        err,
        GeometryError::DataLengthMismatch {
            which: "mask",
            expected: W * H,
            actual: W * H + 1
        }
    );
}

#[test]
fn depth_data_shorter_than_width_times_height_is_reported() {
    let k = intrinsics();
    let p = params();
    let mut depth = flat_depth(W, H, 1.0);
    depth.data.truncate(100);
    let err = expect_err(compute(&full_mask(W, H), &depth, &k, &p));
    assert_eq!(
        err,
        GeometryError::DataLengthMismatch {
            which: "depth",
            expected: W * H,
            actual: 100
        }
    );
    let msg = err.to_string();
    assert!(
        msg.contains("3072") && msg.contains("100"),
        "message lacks numbers: {msg}"
    );
}

#[test]
fn depth_data_longer_than_width_times_height_is_reported() {
    let k = intrinsics();
    let p = params();
    let mut depth = flat_depth(W, H, 1.0);
    depth.data.extend([1.0; 5]);
    let err = expect_err(compute(&full_mask(W, H), &depth, &k, &p));
    assert_eq!(
        err,
        GeometryError::DataLengthMismatch {
            which: "depth",
            expected: W * H,
            actual: W * H + 5
        }
    );
}

// ---------- B: intrinsics ----------

#[test]
fn invalid_intrinsics_are_rejected() {
    let p = params();
    let mask = full_mask(W, H);
    let depth = flat_depth(W, H, 1.0);
    let cases: Vec<IntrinsicsCase> = vec![
        ("fx = 0", |k| k.fx = 0.0),
        ("fx < 0", |k| k.fx = -500.0),
        ("fx NaN", |k| k.fx = f64::NAN),
        ("fx inf", |k| k.fx = f64::INFINITY),
        ("fy = 0", |k| k.fy = 0.0),
        ("fy < 0", |k| k.fy = -500.0),
        ("fy NaN", |k| k.fy = f64::NAN),
        ("fy inf", |k| k.fy = f64::INFINITY),
        ("cx NaN", |k| k.cx = f64::NAN),
        ("cx inf", |k| k.cx = f64::INFINITY),
        ("cy NaN", |k| k.cy = f64::NAN),
        ("cy -inf", |k| k.cy = f64::NEG_INFINITY),
    ];
    for (name, mutate) in cases {
        let mut k = intrinsics();
        mutate(&mut k);
        match compute(&mask, &depth, &k, &p) {
            Err(GeometryError::InvalidIntrinsics(msg)) => {
                assert!(!msg.is_empty(), "{name}: empty message")
            }
            Err(e) => panic!("{name}: expected InvalidIntrinsics, got {e:?}"),
            Ok(_) => panic!("{name}: expected InvalidIntrinsics, got Ok"),
        }
    }
}

/// Principal point may legitimately lie outside the image (finite, any sign).
#[test]
fn finite_principal_point_outside_image_is_accepted() {
    let p = params();
    let mut k = intrinsics();
    k.cx = -10.0;
    k.cy = 1000.0;
    assert!(compute(&full_mask(W, H), &flat_depth(W, H, 1.0), &k, &p).is_ok());
}
