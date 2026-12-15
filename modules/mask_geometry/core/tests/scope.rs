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
