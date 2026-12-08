//! Plane not computed is NOT FAILED (G4): the result is Ok with the centroid
//! and points, `plane == None` and a `plane_status` saying why.
mod common;

use common::*;
use mask_geometry_core::{compute, CentroidSource, Geometry, PlaneStatus};

/// Points and centroid (all valid points) are still reported correctly.
fn assert_points_and_centroid(
    g: &Geometry,
    mask: &mask_geometry_core::Mask,
    depth: &mask_geometry_core::DepthImage,
) {
    let k = intrinsics();
    let p = params();
    let exp = expected_points(mask, depth, &k, &p);
    assert_eq!(g.points, exp, "points");
    assert_point_close(g.centroid, centroid(&exp), 1e-9, "centroid");
    assert_eq!(g.centroid_source, CentroidSource::AllValid);
}

// ---------- too few points for a plane ----------

/// Two valid points with min_plane_points = 10: Ok, centroid = their mean.
#[test]
fn two_valid_points_give_centroid_and_too_few_points_status() {
    let k = intrinsics();
    let p = params(); // min_plane_points = 10
    let depth = flat_depth(W, H, 1.0);
    let mut mask = empty_mask(W, H);
    mask.data[5 * W + 5] = true;
    mask.data[6 * W + 7] = true;

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(
        g.plane_status,
        PlaneStatus::TooFewPoints {
            found: 2,
            required: 10
        }
    );
    let a = backproject(&k, 5, 5, 1.0);
    let b = backproject(&k, 7, 6, 1.0);
    assert_eq!(g.points, vec![a, b], "points");
    assert_point_close(g.centroid, centroid(&[a, b]), 1e-12, "centroid");
    assert_eq!(g.centroid_source, CentroidSource::AllValid);
}

/// One valid point: the centroid is that point.
#[test]
fn single_valid_point_is_the_centroid() {
    let k = intrinsics();
    let p = params();
    let depth = flat_depth(W, H, 1.5);
    let mut mask = empty_mask(W, H);
    mask.data[30 * W + 12] = true;

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(
        g.plane_status,
        PlaneStatus::TooFewPoints {
            found: 1,
            required: 10
        }
    );
    assert_point_close(g.centroid, backproject(&k, 12, 30, 1.5), 1e-12, "centroid");
}

/// Masked pixels with invalid depth do not count toward min_plane_points.
#[test]
fn invalid_depth_does_not_count_toward_min_plane_points() {
    let k = intrinsics();
    let p = params();
    let mut depth = flat_depth(W, H, 0.0);
    depth.data[0] = 1.0;
    depth.data[1] = 1.0;
    let mask = full_mask(W, H);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(
        g.plane_status,
        PlaneStatus::TooFewPoints {
            found: 2,
            required: 10
        }
    );
    assert_points_and_centroid(&g, &mask, &depth);
}

/// With the minimum allowed min_plane_points = 3, two points are still too few.
#[test]
fn two_points_are_too_few_even_at_min_plane_points_three() {
    let k = intrinsics();
    let mut p = params();
    p.min_plane_points = 3;
    let mut mask = empty_mask(W, H);
    mask.data[10 * W + 10] = true;
    mask.data[20 * W + 30] = true;

    let g = expect_ok(compute(&mask, &flat_depth(W, H, 1.0), &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(
        g.plane_status,
        PlaneStatus::TooFewPoints {
            found: 2,
            required: 3
        }
    );
}

/// Exactly min_plane_points non-collinear points on a plane: fitted.
#[test]
fn exactly_min_plane_points_is_fitted() {
    let k = intrinsics();
    let p = params(); // min_plane_points = 10
    let mask = rect_mask(W, H, 20, 20, 25, 22); // 5 x 2 = 10 pixels
    let depth = flat_depth(W, H, 1.0);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    let pl = fitted(&g);
    assert_point_close(pl.normal, p3(0.0, 0.0, -1.0), 1e-9, "normal");
    assert_close(pl.d, 1.0, 1e-9, "d");
    assert_points_and_centroid(&g, &mask, &depth);
}

// ---------- plane fit disabled ----------

/// plane_fit_enabled = false: no fit, plane None, status Disabled; centroid
/// and points as usual.
#[test]
fn plane_fit_disabled_gives_no_plane_and_disabled_status() {
    let k = intrinsics();
    let mut p = params();
    p.plane_fit_enabled = false;
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let depth = plane_depth(&k, W, H, n, d);
    let mask = rect_mask(W, H, 4, 4, 60, 44);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(g.plane_status, PlaneStatus::Disabled);
    assert_points_and_centroid(&g, &mask, &depth);
}

// ---------- low inlier ratio ----------

/// Known inlier ratio: plane z = 1 with 40% of points pushed to 1.5..2.0 m.
/// With min_inlier_ratio = 0.9 the plane is dropped and the status carries the
/// measured ratio and the minimum.
#[test]
fn low_inlier_ratio_reports_ratio_and_min() {
    let k = intrinsics();
    let mut p = params();
    p.min_inlier_ratio = 0.9;
    let mut depth = flat_depth(W, H, 1.0);
    let mask = full_mask(W, H);
    let mut rng = Rng::new(0x5EED_0A10);
    let mut idx: Vec<usize> = (0..W * H).collect();
    rng.shuffle(&mut idx);
    let n_out = W * H * 2 / 5;
    for &i in &idx[..n_out] {
        depth.data[i] = rng.range(1.5, 2.0) as f32;
    }

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    let expected_ratio = (W * H - n_out) as f64 / (W * H) as f64;
    match g.plane_status {
        PlaneStatus::LowInlierRatio { ratio, min } => {
            assert_close(ratio, expected_ratio, 1e-12, "ratio");
            assert_eq!(min, 0.9, "min");
        }
        other => panic!("expected LowInlierRatio, got {other:?}"),
    }
    assert_points_and_centroid(&g, &mask, &depth);
}

/// Test 12: randomly scattered depth cannot satisfy min_inlier_ratio = 0.9.
#[test]
fn random_scatter_gives_low_inlier_ratio() {
    let k = intrinsics();
    let mut p = params();
    p.min_inlier_ratio = 0.9;
    let mut rng = Rng::new(0x5EED_0012);
    let depth = depth_from_fn(W, H, |_, _| rng.range(0.5, 5.0) as f32);
    let mask = full_mask(W, H);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    match g.plane_status {
        PlaneStatus::LowInlierRatio { ratio, min } => {
            assert!((0.0..0.9).contains(&ratio), "ratio {ratio}");
            assert_eq!(min, 0.9, "min");
        }
        other => panic!("expected LowInlierRatio, got {other:?}"),
    }
    assert_points_and_centroid(&g, &mask, &depth);
}

// ---------- collinear ----------

/// A single-row mask on the z = 1 plane gives exactly collinear points.
#[test]
fn single_row_mask_on_fronto_plane_is_collinear() {
    let k = intrinsics();
    let p = params();
    let mask = rect_mask(W, H, 0, 20, W, 21);
    let depth = flat_depth(W, H, 1.0);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(g.plane_status, PlaneStatus::Collinear);
    assert_points_and_centroid(&g, &mask, &depth);
}

/// A single-row mask on a tilted plane: the points lie on one 3D line
/// (plane ∩ the row's viewing plane); f32 depth rounding must not turn that
/// line into an accepted plane.
#[test]
fn single_row_mask_on_tilted_plane_is_collinear() {
    let k = intrinsics();
    let p = params();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let mask = rect_mask(W, H, 0, 10, W, 11);
    let depth = plane_depth(&k, W, H, n, d);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(g.plane_status, PlaneStatus::Collinear);
    assert_points_and_centroid(&g, &mask, &depth);
}

/// Same for a single column.
#[test]
fn single_column_mask_on_tilted_plane_is_collinear() {
    let k = intrinsics();
    let p = params();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let mask = rect_mask(W, H, 40, 0, 41, H);
    let depth = plane_depth(&k, W, H, n, d);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(g.plane_status, PlaneStatus::Collinear);
    assert_points_and_centroid(&g, &mask, &depth);
}

// ---------- no inliers ----------

/// F: with min_inlier_ratio = 0 a plane with zero inliers must still not be
/// reported. A tiny threshold on noisy depth makes the refined plane miss
/// every point. Over several seeds/thresholds: always Ok; a fitted plane has
/// inlier_ratio > 0; otherwise the status is NoInliers.
#[test]
fn zero_inliers_gives_no_plane_even_with_min_inlier_ratio_zero() {
    let k = intrinsics();
    let mut rng = Rng::new(0x5EED_00F0);
    let depth = depth_from_fn(W, H, |_, _| (1.0 + 0.002 * rng.gaussian()) as f32);
    let mask = full_mask(W, H);

    let mut bad = Vec::new();
    for &thr in &[1e-12, 1e-13, 1e-14, 1e-15] {
        for seed in 0..8u64 {
            let mut p = params();
            p.min_inlier_ratio = 0.0;
            p.ransac_distance_threshold_m = thr;
            p.ransac_seed = seed;
            let g = expect_ok(
                compute(&mask, &depth, &k, &p),
                &format!("thr {thr}, seed {seed}"),
            );
            assert_points_and_centroid(&g, &mask, &depth);
            match (g.plane, g.plane_status) {
                (Some(pl), PlaneStatus::Fitted) if pl.inlier_ratio > 0.0 => {}
                (None, PlaneStatus::NoInliers) => {}
                (pl, st) => bad.push((thr, seed, pl.map(|x| x.inlier_ratio), st)),
            }
        }
    }
    assert!(
        bad.is_empty(),
        "(threshold, seed, inlier_ratio, status) not Fitted(>0) or NoInliers: {bad:?}"
    );
}
