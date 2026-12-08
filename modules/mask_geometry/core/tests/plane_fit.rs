//! Center point and plane fit: first cut (issue #1), tilted plane, noise, outliers.
mod common;

use common::*;
use mask_geometry_core::compute;

/// Test 1 (first cut): fronto-parallel plane z = 1.0 + rectangular mask.
#[test]
fn first_cut_fronto_parallel_plane_rect_mask() {
    let k = intrinsics();
    let p = params();
    let depth = flat_depth(W, H, 1.0);
    let mask = rect_mask(W, H, 10, 8, 50, 40);

    let g = compute(&mask, &depth, &k, &p).expect("compute should succeed");

    // expected center = mean of back-projected rect pixels, computed here
    let mut pts = Vec::new();
    for v in 8..40 {
        for u in 10..50 {
            pts.push(backproject(&k, u, v, 1.0));
        }
    }
    let c = centroid(&pts);
    assert_point_close(g.center, c, 1e-9, "center");

    assert_point_close(g.plane.normal, p3(0.0, 0.0, -1.0), 1e-9, "normal");
    assert_close(g.plane.d, 1.0, 1e-9, "d");
    assert_eq!(g.plane.inlier_ratio, 1.0, "inlier_ratio");
    assert_close(g.plane.rms_error_m, 0.0, 1e-9, "rms_error_m");
}

/// Test 2: tilted plane built by intersecting pixel rays with a known plane.
#[test]
fn tilted_plane_normal_and_d_match_known_plane() {
    let k = intrinsics();
    let p = params();
    let (n_true, d_true) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let depth = plane_depth(&k, W, H, n_true, d_true);
    let mask = rect_mask(W, H, 4, 4, 60, 44);

    let g = compute(&mask, &depth, &k, &p).expect("compute should succeed");

    assert_close(norm(g.plane.normal), 1.0, 1e-9, "normal is unit length");
    assert!(
        dot(g.plane.normal, g.center) < 0.0,
        "normal must face the camera (n·center < 0), got n = {:?}",
        g.plane.normal
    );
    let a = angle(g.plane.normal, n_true);
    assert!(a < 1e-6, "normal angle error {a} rad >= 1e-6");
    assert_close(g.plane.d, d_true, 1e-6, "d");
    assert_close(g.plane.inlier_ratio, 1.0, 1e-12, "inlier_ratio");
    assert!(g.plane.rms_error_m < 1e-6, "rms {}", g.plane.rms_error_m);
}

/// Test 6: σ = 2 mm Gaussian depth noise.
#[test]
fn gaussian_noise_2mm_normal_within_1deg_center_within_5mm() {
    let k = intrinsics();
    let p = params();
    let (n_true, d_true) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let clean = plane_depth(&k, W, H, n_true, d_true);
    let mask = full_mask(W, H);
    let clean_center = centroid(&expected_points(&mask, &clean, &k, &p));

    let mut rng = Rng::new(0x5EED_0006);
    let noisy = depth_from_fn(W, H, |u, v| {
        (clean.data[v * W + u] as f64 + 0.002 * rng.gaussian()) as f32
    });

    let g = compute(&mask, &noisy, &k, &p).expect("compute should succeed");

    let a = angle(g.plane.normal, n_true);
    assert!(
        a < 1f64.to_radians(),
        "normal angle error {} deg",
        a.to_degrees()
    );
    let e = dist(g.center, clean_center);
    assert!(e < 0.005, "center error {e} m >= 5 mm");
    assert!(g.plane.rms_error_m > 0.0, "rms should reflect the noise");
    assert!(g.plane.rms_error_m < 0.01, "rms {}", g.plane.rms_error_m);
}

/// Test 7: 20% of points pushed > 0.2 m off the plane; RANSAC must reject them.
#[test]
fn outliers_20_percent_rejected_by_ransac() {
    let k = intrinsics();
    let p = params();
    let (n_true, d_true) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let mut depth = plane_depth(&k, W, H, n_true, d_true);
    let mask = full_mask(W, H);

    let mut rng = Rng::new(0x5EED_0007);
    let mut idx: Vec<usize> = (0..W * H).collect();
    rng.shuffle(&mut idx);
    let n_out = W * H / 5;
    for &i in &idx[..n_out] {
        // shift along the ray by 0.3..0.6 m (either side); |n·r| > 0.9 here,
        // so the point-to-plane distance is > 0.27 m.
        let sign = if rng.uniform() < 0.5 { -1.0 } else { 1.0 };
        let shift = sign * rng.range(0.3, 0.6);
        depth.data[i] = (depth.data[i] as f64 + shift) as f32;
    }
    // sanity of the synthetic scene
    for &i in &idx[..n_out] {
        let (u, v) = (i % W, i / W);
        let q = backproject(&k, u, v, depth.data[i]);
        assert!((dot(n_true, q) + d_true).abs() > 0.2, "outlier too close");
    }

    let g = compute(&mask, &depth, &k, &p).expect("compute should succeed");

    let a = angle(g.plane.normal, n_true);
    assert!(
        a < 1f64.to_radians(),
        "normal angle error {} deg",
        a.to_degrees()
    );
    assert_close(g.plane.inlier_ratio, 0.8, 0.05, "inlier_ratio");
    assert_eq!(g.points.len(), W * H, "outliers are still valid points");
}

/// E (G1): with outliers present, center is the centroid of ALL valid points,
/// outliers included — not the plane inliers' centroid.
#[test]
fn center_is_centroid_of_all_valid_points_including_outliers() {
    let k = intrinsics();
    let p = params();
    let mut depth = flat_depth(W, H, 1.0);
    let mask = full_mask(W, H);

    let mut rng = Rng::new(0x5EED_00E0);
    let mut idx: Vec<usize> = (0..W * H).collect();
    rng.shuffle(&mut idx);
    for &i in &idx[..W * H / 5] {
        depth.data[i] = rng.range(1.5, 2.0) as f32; // all on the far side
    }

    let g = compute(&mask, &depth, &k, &p).expect("compute should succeed");

    let all = expected_points(&mask, &depth, &k, &p);
    let inliers: Vec<_> = all.iter().copied().filter(|q| q.z == 1.0).collect();
    let c_all = centroid(&all);
    let c_in = centroid(&inliers);
    assert!(
        dist(c_all, c_in) > 0.05,
        "scene sanity: centroids must differ"
    );

    assert_point_close(
        g.center,
        c_all,
        1e-9,
        "center = centroid of all valid points",
    );
    let n_in = (W * H - W * H / 5) as f64;
    assert_close(
        g.plane.inlier_ratio,
        n_in / (W * H) as f64,
        1e-12,
        "inlier_ratio",
    );
}
