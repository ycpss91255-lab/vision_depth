mod common;

use common::*;
use mask_geometry_core::{compute, Geometry, GeometryError, Intrinsics};

fn small_plane(tilt_deg: f64) -> Result<Geometry, GeometryError> {
    let k = Intrinsics {
        cx: 1.5,
        cy: 2.5,
        ..intrinsics()
    };
    let (sin, cos) = tilt_deg.to_radians().sin_cos();
    let (n, d) = plane_through(p3(sin, 0.0, cos), p3(0.0, 0.0, 1.0));
    let depth = plane_depth(&k, 8, 6, n, d);
    compute(&rect_mask(8, 6, 0, 1, 4, 5), &depth, &k, &params())
}

#[test]
fn steep_small_plane_is_rejected_with_measured_tilt_and_limit() {
    let error = expect_err(small_plane(85.0));
    assert_eq!(error.to_string(), "tilt_deg 85.0 > max_tilt_deg 80.0");
}

#[test]
fn front_facing_small_plane_keeps_geometry() {
    let g = expect_ok(small_plane(0.0), "front facing");
    assert_eq!(g.points.len(), 16);
    assert_point_close(g.centroid, p3(0.0, 0.0, 1.0), 1e-9, "centroid");
    let plane = fitted(&g);
    assert_point_close(plane.normal, p3(0.0, 0.0, -1.0), 1e-9, "normal");
    assert_close(plane.d, 1.0, 1e-9, "offset");
}

#[test]
fn scope_uses_filtered_count_and_inclusive_limits_even_without_a_plane() {
    let mut p = params();
    p.plane_fit_enabled = false;
    p.min_valid_points = 16;
    p.min_centroid_z_m = 1.0;
    p.max_centroid_z_m = 1.0;
    let mut d = flat_depth(4, 4, 1.0);
    let run = |p: &mask_geometry_core::Params, d: &mask_geometry_core::DepthImage| {
        compute(&full_mask(4, 4), d, &intrinsics(), p)
    };
    expect_ok(run(&p, &d), "exact limits");
    p.min_centroid_z_m = 1.0000001;
    p.max_centroid_z_m = 2.0;
    assert_eq!(
        expect_err(run(&p, &d)).to_string(),
        "centroid_z_m 1.0000000 < min_centroid_z_m 1.0000001"
    );
    p.min_centroid_z_m = 0.1;
    p.max_centroid_z_m = 0.9;
    assert_eq!(
        expect_err(run(&p, &d)).to_string(),
        "centroid_z_m 1.000000 > max_centroid_z_m 0.900000"
    );
    d.data[0] = 0.0;
    assert_eq!(
        expect_err(run(&p, &d)).to_string(),
        "valid_points 15 < min_valid_points 16"
    );
}

#[test]
fn rmse_limit_uses_the_fitted_plane() {
    let mut p = params();
    let mut d = flat_depth(4, 4, 1.0);
    d.data[0] = 1.001;
    let run = |p: &mask_geometry_core::Params| compute(&full_mask(4, 4), &d, &intrinsics(), p);
    let rmse = fitted(&expect_ok(run(&p), "fit")).rmse_m;
    p.max_plane_rmse_m = rmse;
    expect_ok(run(&p), "exact rmse");
    p.max_plane_rmse_m = 0.0;
    assert_eq!(
        expect_err(run(&p)).to_string(),
        format!("plane_rmse_m {rmse:.6} > max_plane_rmse_m 0.000000")
    );
}

#[test]
fn span_uses_the_short_side_and_both_limits_are_inclusive() {
    let mut p = params();
    let mut d = flat_depth(16, 4, 1.);
    let run = |p: &mask_geometry_core::Params, d: &mask_geometry_core::DepthImage| {
        compute(&full_mask(16, 4), d, &intrinsics(), p)
    };
    let flat = fitted(&expect_ok(run(&p, &d), "flat"));
    assert_close(
        flat.mask_span_m,
        15_f64.sqrt() / intrinsics().fy,
        1e-12,
        "span",
    );
    assert_eq!(flat.sigma_perp_m, 0.);
    assert_eq!(flat.inlier_distance_m, p.ransac_distance_threshold_m);
    p.min_mask_span_m = flat.mask_span_m;
    expect_ok(run(&p, &d), "exact span");
    p.min_mask_span_m = 0.01;
    assert!(expect_err(run(&p, &d))
        .to_string()
        .contains("< min_mask_span_m"));
    p.min_mask_span_m = 0.;
    d.data[0] = 1.001;
    let plane = fitted(&expect_ok(run(&p, &d), "noisy"));
    p.min_mask_span_sigma = plane.mask_span_m / plane.rmse_m;
    expect_ok(run(&p, &d), "exact relative limit");
    p.min_mask_span_sigma += 1.;
    assert!(expect_err(run(&p, &d))
        .to_string()
        .contains("< min_mask_span_sigma"));
}
