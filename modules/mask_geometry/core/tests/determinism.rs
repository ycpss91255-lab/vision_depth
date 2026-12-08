//! Test 13: same seed -> bit-identical output.
mod common;

use common::*;
use mask_geometry_core::compute;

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

    let a = compute(&mask, &depth, &k, &p).expect("first compute");
    let b = compute(&mask, &depth, &k, &p).expect("second compute");

    assert_eq!(a.points, b.points);
    assert_eq!(a.center, b.center);
    assert_eq!(a.plane.normal, b.plane.normal);
    assert_eq!(a.plane.d.to_bits(), b.plane.d.to_bits());
    assert_eq!(
        a.plane.inlier_ratio.to_bits(),
        b.plane.inlier_ratio.to_bits()
    );
    assert_eq!(a.plane.rms_error_m.to_bits(), b.plane.rms_error_m.to_bits());
}
