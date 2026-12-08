//! G1: `centroid_source` selects the centroid of all valid points (default)
//! or of the plane inliers; without a plane it falls back to all valid points.
mod common;

use common::*;
use mask_geometry_core::{compute, CentroidSource, DepthImage, Mask, PlaneStatus, Point3};

/// Tilted plane, 2 mm noise, 20% of points pushed 0.3..0.6 m farther along
/// their ray (all on the far side, so the two centroids clearly differ).
/// Returns (mask, depth, true normal, true d).
fn plane_with_far_outliers() -> (Mask, DepthImage, Point3, f64) {
    let k = intrinsics();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let clean = plane_depth(&k, W, H, n, d);
    let mut rng = Rng::new(0x5EED_0C01);
    let mut depth = depth_from_fn(W, H, |u, v| {
        (clean.data[v * W + u] as f64 + 0.002 * rng.gaussian()) as f32
    });
    let mut idx: Vec<usize> = (0..W * H).collect();
    rng.shuffle(&mut idx);
    for &i in &idx[..W * H / 5] {
        depth.data[i] = (clean.data[i] as f64 + rng.range(0.3, 0.6)) as f32;
    }
    (full_mask(W, H), depth, n, d)
}

/// Test-side inlier set: valid points within the threshold of the TRUE plane.
fn true_inliers(pts: &[Point3], n: Point3, d: f64, thr: f64) -> Vec<Point3> {
    pts.iter()
        .copied()
        .filter(|&q| (dot(n, q) + d).abs() <= thr)
        .collect()
}

#[test]
fn plane_inliers_centroid_excludes_outliers() {
    let k = intrinsics();
    let mut p = params();
    p.centroid_source = CentroidSource::PlaneInliers;
    let (mask, depth, n, d) = plane_with_far_outliers();

    let all = expected_points(&mask, &depth, &k, &p);
    let inl = true_inliers(&all, n, d, p.ransac_distance_threshold_m);
    let (c_all, c_in) = (centroid(&all), centroid(&inl));
    assert!(
        dist(c_all, c_in) > 0.05,
        "scene sanity: centroids must differ"
    );
    assert!(
        inl.len() > all.len() * 3 / 4,
        "scene sanity: {} inliers",
        inl.len()
    );

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    fitted(&g);
    assert_eq!(g.centroid_source, CentroidSource::PlaneInliers);
    assert_point_close(g.centroid, c_in, 0.005, "centroid = plane-inlier centroid");
    assert!(
        dist(g.centroid, c_all) > 0.04,
        "centroid {:?} must not be the all-valid centroid {c_all:?}",
        g.centroid
    );
    // the outliers are still in the point cloud
    assert_eq!(g.points, all, "points include outliers");
}

/// On an exact plane with far outliers the inlier set is unambiguous, so the
/// plane-inlier centroid matches to rounding.
#[test]
fn plane_inliers_centroid_exact_on_fronto_plane() {
    let k = intrinsics();
    let mut p = params();
    p.centroid_source = CentroidSource::PlaneInliers;
    let mut depth = flat_depth(W, H, 1.0);
    let mask = full_mask(W, H);
    let mut rng = Rng::new(0x5EED_0C02);
    let mut idx: Vec<usize> = (0..W * H).collect();
    rng.shuffle(&mut idx);
    for &i in &idx[..W * H / 5] {
        depth.data[i] = rng.range(1.5, 2.0) as f32;
    }

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    let all = expected_points(&mask, &depth, &k, &p);
    let inl: Vec<_> = all.iter().copied().filter(|q| q.z == 1.0).collect();
    fitted(&g);
    assert_eq!(g.centroid_source, CentroidSource::PlaneInliers);
    assert_point_close(g.centroid, centroid(&inl), 1e-9, "plane-inlier centroid");
}

/// Same scene with the default source: centroid of all valid points.
#[test]
fn all_valid_centroid_includes_outliers() {
    let k = intrinsics();
    let p = params();
    assert_eq!(p.centroid_source, CentroidSource::AllValid, "baseline");
    let (mask, depth, _, _) = plane_with_far_outliers();

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    let all = expected_points(&mask, &depth, &k, &p);
    fitted(&g);
    assert_eq!(g.centroid_source, CentroidSource::AllValid);
    assert_point_close(g.centroid, centroid(&all), 1e-9, "all-valid centroid");
}

// ---------- fallback when no plane is available ----------

#[test]
fn plane_inliers_falls_back_to_all_valid_when_fit_disabled() {
    let k = intrinsics();
    let mut p = params();
    p.centroid_source = CentroidSource::PlaneInliers;
    p.plane_fit_enabled = false;
    let (mask, depth, _, _) = plane_with_far_outliers();

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(g.plane_status, PlaneStatus::Disabled);
    assert_eq!(g.centroid_source, CentroidSource::AllValid, "fallback");
    let all = expected_points(&mask, &depth, &k, &p);
    assert_point_close(g.centroid, centroid(&all), 1e-9, "all-valid centroid");
}

#[test]
fn plane_inliers_falls_back_to_all_valid_when_collinear() {
    let k = intrinsics();
    let mut p = params();
    p.centroid_source = CentroidSource::PlaneInliers;
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let mask = rect_mask(W, H, 0, 10, W, 11);
    let depth = plane_depth(&k, W, H, n, d);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert_eq!(g.plane_status, PlaneStatus::Collinear);
    assert_eq!(g.centroid_source, CentroidSource::AllValid, "fallback");
    let all = expected_points(&mask, &depth, &k, &p);
    assert_point_close(g.centroid, centroid(&all), 1e-9, "all-valid centroid");
}

#[test]
fn plane_inliers_falls_back_to_all_valid_when_too_few_points() {
    let k = intrinsics();
    let mut p = params();
    p.centroid_source = CentroidSource::PlaneInliers;
    let mut mask = empty_mask(W, H);
    mask.data[5 * W + 5] = true;
    mask.data[6 * W + 7] = true;
    let depth = flat_depth(W, H, 1.0);

    let g = expect_ok(compute(&mask, &depth, &k, &p), "compute");

    assert_no_plane(&g);
    assert!(
        matches!(g.plane_status, PlaneStatus::TooFewPoints { .. }),
        "{:?}",
        g.plane_status
    );
    assert_eq!(g.centroid_source, CentroidSource::AllValid, "fallback");
    let all = expected_points(&mask, &depth, &k, &p);
    assert_point_close(g.centroid, centroid(&all), 1e-12, "all-valid centroid");
}
