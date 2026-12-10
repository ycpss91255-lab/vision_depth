use crate::{DepthImage, Intrinsics, Mask, Params, Point3};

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

fn is_valid_depth(z: f64, p: &Params) -> bool {
    z.is_finite() && z != 0.0 && z >= p.min_depth_m && z <= p.max_depth_m
}
