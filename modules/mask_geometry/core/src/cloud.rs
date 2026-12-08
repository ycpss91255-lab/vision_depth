//! Back-projection of masked depth pixels into a camera-frame point cloud.

use crate::{DepthImage, Intrinsics, Mask, Params, Point3};

/// Back-project every masked pixel with a valid depth (see [`is_valid_depth`]).
///
/// Pinhole model with integer pixel coordinates (`u` = column, `v` = row,
/// no `+0.5` offset): `x = (u - cx)·z / fx`, `y = (v - cy)·z / fy`.
/// Points are returned in row-major pixel order.
///
/// `mask` and `depth` must already have the same `(width, height)` and
/// `data.len() == width * height` (checked by `compute`).
pub(crate) fn backproject(
    mask: &Mask,
    depth: &DepthImage,
    k: &Intrinsics,
    p: &Params,
) -> Vec<Point3> {
    let mut out = Vec::new();
    for v in 0..depth.height {
        for u in 0..depth.width {
            let i = v * depth.width + u;
            if !mask.data[i] {
                continue;
            }
            let z = f64::from(depth.data[i]);
            if !is_valid_depth(z, p) {
                continue;
            }
            out.push(Point3 {
                x: (u as f64 - k.cx) * z / k.fx,
                y: (v as f64 - k.cy) * z / k.fy,
                z,
            });
        }
    }
    out
}

/// A depth is valid when it is finite, non-zero ("no reading") and inside the
/// closed interval `[min_depth_m, max_depth_m]`.
///
/// The explicit `z != 0` check matters when `min_depth_m == 0`.
fn is_valid_depth(z: f64, p: &Params) -> bool {
    z.is_finite() && z != 0.0 && z >= p.min_depth_m && z <= p.max_depth_m
}
