#![allow(dead_code)]

use mask_geometry_core::{
    CentroidSource, DepthImage, Geometry, GeometryError, Intrinsics, Mask, Params, Plane,
    PlaneStatus, Point3,
};

pub const W: usize = 64;
pub const H: usize = 48;

pub fn intrinsics() -> Intrinsics {
    Intrinsics {
        fx: 500.0,
        fy: 500.0,
        cx: 32.0,
        cy: 24.0,
    }
}

pub fn params() -> Params {
    Params {
        min_depth_m: 0.1,
        max_depth_m: 10.0,
        plane_fit_enabled: true,
        min_valid_points: 1,
        min_centroid_z_m: 0.001,
        max_centroid_z_m: 100.0,
        max_tilt_deg: 80.0,
        max_plane_rmse_m: 1.0,
        min_mask_span_m: 0.0,
        min_mask_span_sigma: 0.0,
        min_plane_points: 10,
        ransac_distance_threshold_m: 0.01,
        ransac_distance_sigma_multiplier: 3.0,
        ransac_max_distance_m: 0.015,
        ransac_max_iterations: 200,
        ransac_seed: 42,
        min_inlier_ratio: 0.5,
        centroid_source: CentroidSource::AllValid,
    }
}

pub fn check_invariant(g: &Geometry) {
    assert_eq!(
        g.plane_status == PlaneStatus::Fitted,
        g.plane.is_some(),
        "invariant Fitted <=> Some broken: status {:?}, plane {:?}",
        g.plane_status,
        g.plane
    );
}

pub fn expect_ok(r: Result<Geometry, GeometryError>, what: &str) -> Geometry {
    match r {
        Ok(g) => {
            check_invariant(&g);
            g
        }
        Err(e) => panic!("{what}: expected Ok, got Err({e:?})"),
    }
}

pub fn expect_err(r: Result<Geometry, GeometryError>) -> GeometryError {
    match r {
        Ok(g) => panic!(
            "expected Err, got Ok (status {:?}, {} points)",
            g.plane_status,
            g.points.len()
        ),
        Err(e) => e,
    }
}

pub fn fitted(g: &Geometry) -> Plane {
    check_invariant(g);
    assert_eq!(g.plane_status, PlaneStatus::Fitted, "plane_status");
    g.plane
        .unwrap_or_else(|| panic!("expected a fitted plane, status {:?}", g.plane_status))
}

pub fn assert_no_plane(g: &Geometry) {
    check_invariant(g);
    assert!(
        g.plane.is_none(),
        "expected plane None, got {:?} (status {:?})",
        g.plane,
        g.plane_status
    );
}

pub fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3 { x, y, z }
}

pub fn dot(a: Point3, b: Point3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

pub fn cross(a: Point3, b: Point3) -> Point3 {
    p3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

pub fn norm(a: Point3) -> f64 {
    dot(a, a).sqrt()
}

pub fn normalize(a: Point3) -> Point3 {
    let n = norm(a);
    p3(a.x / n, a.y / n, a.z / n)
}

pub fn dist(a: Point3, b: Point3) -> f64 {
    norm(p3(a.x - b.x, a.y - b.y, a.z - b.z))
}

pub fn angle(a: Point3, b: Point3) -> f64 {
    norm(cross(a, b)).atan2(dot(a, b))
}

pub fn centroid(pts: &[Point3]) -> Point3 {
    let n = pts.len() as f64;
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for p in pts {
        x += p.x;
        y += p.y;
        z += p.z;
    }
    p3(x / n, y / n, z / n)
}

pub fn assert_close(actual: f64, expected: f64, tol: f64, what: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{what}: actual {actual} vs expected {expected} (tol {tol})"
    );
}

pub fn assert_point_close(actual: Point3, expected: Point3, tol: f64, what: &str) {
    assert!(
        dist(actual, expected) <= tol,
        "{what}: actual {actual:?} vs expected {expected:?} (tol {tol})"
    );
}

pub fn backproject(k: &Intrinsics, u: usize, v: usize, depth: f32) -> Point3 {
    let z = depth as f64;
    p3(
        (u as f64 - k.cx) * z / k.fx,
        (v as f64 - k.cy) * z / k.fy,
        z,
    )
}

pub fn ray_plane_depth(k: &Intrinsics, u: usize, v: usize, n: Point3, d: f64) -> f64 {
    let r = p3((u as f64 - k.cx) / k.fx, (v as f64 - k.cy) / k.fy, 1.0);
    -d / dot(n, r)
}

pub fn plane_through(n: Point3, p0: Point3) -> (Point3, f64) {
    let mut n = normalize(n);
    let mut d = -dot(n, p0);
    if d < 0.0 {
        n = p3(-n.x, -n.y, -n.z);
        d = -d;
    }
    (n, d)
}

pub fn depth_from_fn(w: usize, h: usize, mut f: impl FnMut(usize, usize) -> f32) -> DepthImage {
    let mut data = Vec::with_capacity(w * h);
    for v in 0..h {
        for u in 0..w {
            data.push(f(u, v));
        }
    }
    DepthImage {
        width: w,
        height: h,
        data,
    }
}

pub fn flat_depth(w: usize, h: usize, z: f32) -> DepthImage {
    depth_from_fn(w, h, |_, _| z)
}

pub fn plane_depth(k: &Intrinsics, w: usize, h: usize, n: Point3, d: f64) -> DepthImage {
    depth_from_fn(w, h, |u, v| ray_plane_depth(k, u, v, n, d) as f32)
}

pub fn empty_mask(w: usize, h: usize) -> Mask {
    Mask {
        width: w,
        height: h,
        data: vec![false; w * h],
    }
}

pub fn full_mask(w: usize, h: usize) -> Mask {
    Mask {
        width: w,
        height: h,
        data: vec![true; w * h],
    }
}

pub fn rect_mask(w: usize, h: usize, u0: usize, v0: usize, u1: usize, v1: usize) -> Mask {
    let mut m = empty_mask(w, h);
    for v in v0..v1 {
        for u in u0..u1 {
            m.data[v * w + u] = true;
        }
    }
    m
}

pub fn expected_points(mask: &Mask, depth: &DepthImage, k: &Intrinsics, p: &Params) -> Vec<Point3> {
    let mut out = Vec::new();
    for v in 0..depth.height {
        for u in 0..depth.width {
            let i = v * depth.width + u;
            let z = depth.data[i];
            if mask.data[i]
                && z.is_finite()
                && z != 0.0
                && z >= p.min_depth_m as f32
                && z <= p.max_depth_m as f32
            {
                out.push(backproject(k, u, v, z));
            }
        }
    }
    out
}

pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed)
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.uniform()
    }

    pub fn gaussian(&mut self) -> f64 {
        let u1 = 1.0 - self.uniform();
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }

    pub fn shuffle<T>(&mut self, v: &mut [T]) {
        for i in (1..v.len()).rev() {
            let j = (self.next_u64() % (i as u64 + 1)) as usize;
            v.swap(i, j);
        }
    }
}
