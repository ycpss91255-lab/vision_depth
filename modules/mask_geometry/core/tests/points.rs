//! Point cloud: back-projection, invalid depth, depth range.
mod common;

use common::*;
use mask_geometry_core::compute;

/// Test 3: count = valid pixels in mask; every point follows the back-projection
/// convention (integer u = col, v = row, no +0.5) in row-major order.
#[test]
fn points_follow_backprojection_in_row_major_order() {
    let k = intrinsics();
    let p = params();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let depth = plane_depth(&k, W, H, n, d);
    let mask = rect_mask(W, H, 5, 3, 37, 29);

    let g = compute(&mask, &depth, &k, &p).expect("compute should succeed");

    assert_eq!(g.points.len(), 32 * 26, "point count");

    // spot checks against the formula: first, last, and an interior pixel
    let check = |idx: usize, u: usize, v: usize| {
        let z = depth.data[v * W + u] as f64;
        let e = p3(
            (u as f64 - 32.0) * z / 500.0,
            (v as f64 - 24.0) * z / 500.0,
            z,
        );
        assert_point_close(
            g.points[idx],
            e,
            1e-12,
            &format!("point[{idx}] (u={u}, v={v})"),
        );
    };
    check(0, 5, 3); // first row-major pixel of the rect
    check(31, 36, 3); // end of first row
    check(32, 5, 4); // start of second row
    check(32 * 26 - 1, 36, 28); // last pixel
    check(10 * 32 + 7, 12, 13); // interior

    // and the full list
    let exp = expected_points(&mask, &depth, &k, &p);
    for (i, (a, e)) in g.points.iter().zip(exp.iter()).enumerate() {
        assert_point_close(*a, *e, 1e-12, &format!("point[{i}]"));
    }
}

/// Test 4: 0, NaN, ±inf and out-of-range depth inside the mask are excluded and
/// do not affect center or plane.
#[test]
fn invalid_depth_values_are_excluded() {
    let k = intrinsics();
    let p = params(); // range [0.1, 10.0]
    let mut depth = flat_depth(W, H, 1.0);
    let mask = rect_mask(W, H, 10, 8, 50, 40);

    let bad: [(usize, usize, f32); 6] = [
        (10, 8, 0.0),
        (20, 15, f32::NAN),
        (30, 20, f32::INFINITY),
        (40, 25, f32::NEG_INFINITY),
        (15, 30, 0.05), // below min_depth_m
        (45, 39, 20.0), // above max_depth_m
    ];
    for &(u, v, z) in &bad {
        depth.data[v * W + u] = z;
    }

    let g = compute(&mask, &depth, &k, &p).expect("compute should succeed");

    assert_eq!(g.points.len(), 40 * 32 - bad.len(), "point count");
    for q in &g.points {
        assert!(
            q.x.is_finite() && q.y.is_finite() && q.z.is_finite(),
            "{q:?}"
        );
        assert_close(q.z, 1.0, 1e-12, "only the z = 1 plane survives");
    }

    let exp = expected_points(&mask, &depth, &k, &p);
    assert_eq!(exp.len(), g.points.len());
    assert_point_close(g.center, centroid(&exp), 1e-9, "center");
    assert_point_close(g.plane.normal, p3(0.0, 0.0, -1.0), 1e-9, "normal");
    assert_close(g.plane.d, 1.0, 1e-9, "d");
    assert_eq!(g.plane.inlier_ratio, 1.0, "inlier_ratio");
}

/// Test 5: min/max depth parameters cut points; the interval is closed.
#[test]
fn depth_range_params_exclude_points_outside_closed_interval() {
    let k = intrinsics();
    let (n, d) = plane_through(p3(0.3, -0.2, -1.0), p3(0.0, 0.0, 1.2));
    let depth = plane_depth(&k, W, H, n, d);
    let mask = full_mask(W, H);

    // pick bounds that are exact pixel depths so the closed interval is exercised
    let mut zs: Vec<f32> = depth.data.clone();
    zs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let lo = zs[zs.len() / 4] as f64;
    let hi = zs[zs.len() * 3 / 4] as f64;

    let mut p = params();
    p.min_depth_m = lo;
    p.max_depth_m = hi;

    let g = compute(&mask, &depth, &k, &p).expect("compute should succeed");

    let exp = expected_points(&mask, &depth, &k, &p);
    assert!(exp.len() < W * H && exp.len() > W * H / 3, "scene sanity");
    assert_eq!(g.points.len(), exp.len(), "point count after range cut");
    for q in &g.points {
        assert!(q.z >= lo && q.z <= hi, "z {} outside [{lo}, {hi}]", q.z);
    }
    assert!(g.points.iter().any(|q| q.z == lo), "min bound is inclusive");
    assert!(g.points.iter().any(|q| q.z == hi), "max bound is inclusive");
    assert_point_close(g.center, centroid(&exp), 1e-9, "center of kept points");
}
