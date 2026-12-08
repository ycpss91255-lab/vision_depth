//! Test 13: same seed -> bit-identical output.
mod common;

use common::*;
use mask_geometry_core::{compute, CentroidSource};

#[test]
fn same_seed_gives_identical_results() {
    let k = intrinsics();
    let p = params();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let clean = plane_depth(&k, W, H, n, d);

    // noise + 20% outliers so RANSAC sampling actually matters
    let mut rng = Rng::new(0x5EED_0013);
    let depth = depth_from_fn(W, H, |u, v| {
        let z = clean.data[v * W + u] as f64;
        if rng.uniform() < 0.2 {
            (z + rng.range(0.3, 0.6)) as f32
        } else {
            (z + 0.002 * rng.gaussian()) as f32
        }
    });
    let mask = full_mask(W, H);

    let a = expect_ok(compute(&mask, &depth, &k, &p), "first compute");
    let b = expect_ok(compute(&mask, &depth, &k, &p), "second compute");

    assert_eq!(a.points, b.points);
    assert_eq!(a.centroid, b.centroid);
    assert_eq!(a.centroid_source, b.centroid_source);
    assert_eq!(a.plane_status, b.plane_status);
    let (pa, pb) = (fitted(&a), fitted(&b));
    assert_eq!(pa.normal, pb.normal);
    assert_eq!(pa.d.to_bits(), pb.d.to_bits());
    assert_eq!(pa.inlier_ratio.to_bits(), pb.inlier_ratio.to_bits());
    assert_eq!(pa.rmse_m.to_bits(), pb.rmse_m.to_bits());
}

/// Same for the plane-inlier centroid: bit-identical across runs.
#[test]
fn same_seed_gives_identical_plane_inlier_centroid() {
    let k = intrinsics();
    let mut p = params();
    p.centroid_source = CentroidSource::PlaneInliers;
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let clean = plane_depth(&k, W, H, n, d);
    let mut rng = Rng::new(0x5EED_0113);
    let depth = depth_from_fn(W, H, |u, v| {
        let z = clean.data[v * W + u] as f64;
        if rng.uniform() < 0.2 {
            (z + rng.range(0.3, 0.6)) as f32
        } else {
            (z + 0.002 * rng.gaussian()) as f32
        }
    });
    let mask = full_mask(W, H);

    let a = expect_ok(compute(&mask, &depth, &k, &p), "first compute");
    let b = expect_ok(compute(&mask, &depth, &k, &p), "second compute");
    assert_eq!(a.centroid_source, CentroidSource::PlaneInliers);
    assert_eq!(a.centroid.x.to_bits(), b.centroid.x.to_bits());
    assert_eq!(a.centroid.y.to_bits(), b.centroid.y.to_bits());
    assert_eq!(a.centroid.z.to_bits(), b.centroid.z.to_bits());
}
