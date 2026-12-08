//! mask_geometry core: mask + aligned depth + camera intrinsics
//! -> point cloud, center point and fitted plane, in the camera frame (D25, D28).
//! Pure Rust; never imports ROS (D9).

mod linalg;
mod rng;

use std::fmt;

use linalg::{smallest_eigenvector, Sym3};
use rng::SplitMix64;

/// Pinhole camera intrinsics (pixels).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Intrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

/// Depth in metres, row-major. `0`, NaN and ±inf are invalid.
#[derive(Debug, Clone, PartialEq)]
pub struct DepthImage {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

/// Object mask, row-major.
#[derive(Debug, Clone, PartialEq)]
pub struct Mask {
    pub width: usize,
    pub height: usize,
    pub data: Vec<bool>,
}

/// Algorithm parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct Params {
    /// Valid depth is the closed interval `[min_depth_m, max_depth_m]`.
    pub min_depth_m: f64,
    pub max_depth_m: f64,
    /// Fewer valid points than this -> `TooFewValidPoints`.
    pub min_valid_points: usize,
    /// Point-to-plane distance `<=` this counts as an inlier.
    pub ransac_distance_threshold_m: f64,
    pub ransac_max_iterations: usize,
    /// Seed of the deterministic RANSAC sampler.
    pub ransac_seed: u64,
    /// In `[0, 1]`; a lower inlier ratio -> `PlaneFitFailed`.
    pub min_inlier_ratio: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Plane `normal·p + d = 0`; `normal` is unit length and faces the camera
/// (`normal·center < 0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub normal: Point3,
    pub d: f64,
    pub inlier_ratio: f64,
    /// RMS point-to-plane distance of the inliers.
    pub rms_error_m: f64,
}

pub struct Geometry {
    /// Valid mask points in row-major pixel order.
    pub points: Vec<Point3>,
    /// Centroid of all valid points.
    pub center: Point3,
    pub plane: Plane,
}

#[derive(Debug, PartialEq)]
pub enum GeometryError {
    /// Sizes as `(width, height)`.
    SizeMismatch {
        mask: (usize, usize),
        depth: (usize, usize),
    },
    InvalidParams(String),
    TooFewValidPoints {
        found: usize,
        required: usize,
    },
    PlaneFitFailed(String),
}

impl fmt::Display for GeometryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GeometryError::SizeMismatch { mask, depth } => write!(
                f,
                "mask size {}x{} does not match depth size {}x{}",
                mask.0, mask.1, depth.0, depth.1
            ),
            GeometryError::InvalidParams(msg) => write!(f, "invalid parameters: {msg}"),
            GeometryError::TooFewValidPoints { found, required } => write!(
                f,
                "too few valid depth points in mask: found {found}, required {required}"
            ),
            GeometryError::PlaneFitFailed(msg) => write!(f, "plane fit failed: {msg}"),
        }
    }
}

impl std::error::Error for GeometryError {}

impl Params {
    pub fn validate(&self) -> Result<(), GeometryError> {
        let invalid = |msg: String| Err(GeometryError::InvalidParams(msg));
        // `!(a >= b)` style comparisons also reject NaN.
        if !(self.min_depth_m >= 0.0) {
            return invalid(format!("min_depth_m {} must be >= 0", self.min_depth_m));
        }
        if !(self.max_depth_m > self.min_depth_m) {
            return invalid(format!(
                "max_depth_m {} must be > min_depth_m {}",
                self.max_depth_m, self.min_depth_m
            ));
        }
        if self.min_valid_points < 3 {
            return invalid(format!(
                "min_valid_points {} must be >= 3",
                self.min_valid_points
            ));
        }
        if !(self.ransac_distance_threshold_m > 0.0) {
            return invalid(format!(
                "ransac_distance_threshold_m {} must be > 0",
                self.ransac_distance_threshold_m
            ));
        }
        if self.ransac_max_iterations == 0 {
            return invalid("ransac_max_iterations must be >= 1".to_string());
        }
        if !(0.0..=1.0).contains(&self.min_inlier_ratio) {
            return invalid(format!(
                "min_inlier_ratio {} must be in [0, 1]",
                self.min_inlier_ratio
            ));
        }
        Ok(())
    }
}

/// Back-project the valid masked depth, then fit a plane (RANSAC + least squares).
pub fn compute(
    mask: &Mask,
    depth: &DepthImage,
    k: &Intrinsics,
    p: &Params,
) -> Result<Geometry, GeometryError> {
    p.validate()?;
    if (mask.width, mask.height) != (depth.width, depth.height) {
        return Err(GeometryError::SizeMismatch {
            mask: (mask.width, mask.height),
            depth: (depth.width, depth.height),
        });
    }

    let points = backproject(mask, depth, k, p);
    if points.len() < p.min_valid_points {
        return Err(GeometryError::TooFewValidPoints {
            found: points.len(),
            required: p.min_valid_points,
        });
    }

    let center = centroid(points.iter());
    let plane = fit_plane(&points, center, p)?;
    Ok(Geometry {
        points,
        center,
        plane,
    })
}

fn backproject(mask: &Mask, depth: &DepthImage, k: &Intrinsics, p: &Params) -> Vec<Point3> {
    let mut out = Vec::new();
    for v in 0..depth.height {
        for u in 0..depth.width {
            let i = v * depth.width + u;
            if !mask.data[i] {
                continue;
            }
            let z = depth.data[i] as f64;
            if !z.is_finite() || z == 0.0 || z < p.min_depth_m || z > p.max_depth_m {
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

fn fit_plane(points: &[Point3], center: Point3, p: &Params) -> Result<Plane, GeometryError> {
    let n = points.len();
    let thr = p.ransac_distance_threshold_m;

    // RANSAC: keep the 3-point hypothesis with the most inliers.
    let mut rng = SplitMix64::new(p.ransac_seed);
    let mut best: Option<(Point3, f64)> = None;
    let mut best_count = 0;
    for _ in 0..p.ransac_max_iterations {
        let a = points[rng.below(n)];
        let b = points[rng.below(n)];
        let c = points[rng.below(n)];
        let Some(h) = plane_from_three(a, b, c) else {
            continue; // degenerate sample (duplicate or collinear)
        };
        let count = points.iter().filter(|&&q| distance(h, q) <= thr).count();
        if count > best_count {
            best_count = count;
            best = Some(h);
        }
    }
    let Some(hyp) = best else {
        return Err(GeometryError::PlaneFitFailed(format!(
            "no non-degenerate 3-point sample in {} iterations over {n} points",
            p.ransac_max_iterations
        )));
    };

    // Least-squares refinement on the RANSAC inliers, then re-score.
    let inliers: Vec<Point3> = points
        .iter()
        .copied()
        .filter(|&q| distance(hyp, q) <= thr)
        .collect();
    let (mut normal, mut d) = least_squares_plane(&inliers);
    if dot(normal, center) > 0.0 {
        normal = scale(normal, -1.0);
        d = -d;
    }

    let mut count = 0usize;
    let mut sq = 0.0;
    for &q in points {
        let e = distance((normal, d), q);
        if e <= thr {
            count += 1;
            sq += e * e;
        }
    }
    let inlier_ratio = count as f64 / n as f64;
    if inlier_ratio < p.min_inlier_ratio {
        return Err(GeometryError::PlaneFitFailed(format!(
            "inlier ratio {inlier_ratio:.4} ({count}/{n}) below min_inlier_ratio {}",
            p.min_inlier_ratio
        )));
    }
    let rms_error_m = if count > 0 {
        (sq / count as f64).sqrt()
    } else {
        0.0
    };
    Ok(Plane {
        normal,
        d,
        inlier_ratio,
        rms_error_m,
    })
}

/// Unit normal and `d` of the plane through three points; `None` if degenerate.
fn plane_from_three(a: Point3, b: Point3, c: Point3) -> Option<(Point3, f64)> {
    let nrm = cross(sub(b, a), sub(c, a));
    let len = dot(nrm, nrm).sqrt();
    if !(len > 1e-12) {
        return None;
    }
    let n = scale(nrm, 1.0 / len);
    Some((n, -dot(n, a)))
}

/// Total least squares: normal = eigenvector of the smallest covariance eigenvalue.
fn least_squares_plane(pts: &[Point3]) -> (Point3, f64) {
    let c = centroid(pts.iter());
    let mut m = Sym3::default();
    for &q in pts {
        m.add_outer(sub(q, c));
    }
    let n = smallest_eigenvector(&m);
    (n, -dot(n, c))
}

fn distance((n, d): (Point3, f64), q: Point3) -> f64 {
    (dot(n, q) + d).abs()
}

fn centroid<'a>(pts: impl ExactSizeIterator<Item = &'a Point3>) -> Point3 {
    let len = pts.len() as f64;
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for q in pts {
        x += q.x;
        y += q.y;
        z += q.z;
    }
    Point3 {
        x: x / len,
        y: y / len,
        z: z / len,
    }
}

fn sub(a: Point3, b: Point3) -> Point3 {
    Point3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}

fn scale(a: Point3, s: f64) -> Point3 {
    Point3 {
        x: a.x * s,
        y: a.y * s,
        z: a.z * s,
    }
}

fn dot(a: Point3, b: Point3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn cross(a: Point3, b: Point3) -> Point3 {
    Point3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}
