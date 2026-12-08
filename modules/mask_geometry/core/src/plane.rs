//! Robust plane fit: RANSAC over 3-point samples, then a total-least-squares
//! refinement on the RANSAC inliers.

use crate::linalg::{smallest_eigenvector, Sym3};
use crate::rng::SplitMix64;
use crate::vec3::{centroid, cross, dot, norm, scale, sub};
use crate::{GeometryError, Params, Plane, Point3};

/// Plane `normal·p + d = 0` with a unit `normal`, without fit statistics.
#[derive(Debug, Clone, Copy)]
struct PlaneEq {
    normal: Point3,
    d: f64,
}

impl PlaneEq {
    /// Plane through three points; `None` if they are duplicate or collinear.
    fn through(a: Point3, b: Point3, c: Point3) -> Option<Self> {
        let n = cross(sub(b, a), sub(c, a));
        let len = norm(n);
        if !(len > 1e-12) {
            return None;
        }
        let normal = scale(n, 1.0 / len);
        Some(PlaneEq {
            normal,
            d: -dot(normal, a),
        })
    }

    /// Absolute point-to-plane distance.
    fn distance(&self, q: Point3) -> f64 {
        (dot(self.normal, q) + self.d).abs()
    }

    /// Flip the plane so that `normal·toward < 0`, i.e. the normal points from
    /// `toward` back to the camera origin.
    fn facing_camera(self, toward: Point3) -> Self {
        if dot(self.normal, toward) > 0.0 {
            PlaneEq {
                normal: scale(self.normal, -1.0),
                d: -self.d,
            }
        } else {
            self
        }
    }
}

/// Fit a plane to `points` (at least 1 point; `compute` guarantees >= 3).
///
/// `center` only decides the normal's sign (`normal·center < 0`).
/// Fails with [`GeometryError::PlaneFitFailed`] when no RANSAC sample is
/// non-degenerate or when the final inlier ratio is below
/// `p.min_inlier_ratio`.
pub(crate) fn fit_plane(
    points: &[Point3],
    center: Point3,
    p: &Params,
) -> Result<Plane, GeometryError> {
    let thr = p.ransac_distance_threshold_m;
    let hypothesis = ransac(points, p)?;
    let inliers: Vec<Point3> = inliers_of(hypothesis, points, thr).collect();
    let plane = least_squares(&inliers).facing_camera(center);
    score(plane, points, p)
}

/// Best 3-point hypothesis (most inliers) over `p.ransac_max_iterations`
/// deterministic samples seeded by `p.ransac_seed`. Ties keep the earliest;
/// a hypothesis needs at least one inlier to be kept.
fn ransac(points: &[Point3], p: &Params) -> Result<PlaneEq, GeometryError> {
    let n = points.len();
    let thr = p.ransac_distance_threshold_m;
    let mut rng = SplitMix64::new(p.ransac_seed);
    let mut best: Option<(PlaneEq, usize)> = None;
    for _ in 0..p.ransac_max_iterations {
        let a = points[rng.below(n)];
        let b = points[rng.below(n)];
        let c = points[rng.below(n)];
        let Some(h) = PlaneEq::through(a, b, c) else {
            continue; // degenerate sample
        };
        let count = inliers_of(h, points, thr).count();
        if count > best.map_or(0, |(_, best_count)| best_count) {
            best = Some((h, count));
        }
    }
    best.map(|(h, _)| h).ok_or_else(|| {
        GeometryError::PlaneFitFailed(format!(
            "no non-degenerate 3-point sample in {} iterations over {n} points",
            p.ransac_max_iterations
        ))
    })
}

/// Total least squares: the normal is the eigenvector of the smallest
/// eigenvalue of the inliers' scatter matrix; the plane passes through their
/// centroid.
fn least_squares(pts: &[Point3]) -> PlaneEq {
    let c = centroid(pts);
    let mut m = Sym3::default();
    for &q in pts {
        m.add_outer(sub(q, c));
    }
    let normal = smallest_eigenvector(&m);
    PlaneEq {
        normal,
        d: -dot(normal, c),
    }
}

/// Inlier ratio and inlier RMS of `plane` over all `points`; rejects the fit
/// if the ratio is below `p.min_inlier_ratio`.
fn score(plane: PlaneEq, points: &[Point3], p: &Params) -> Result<Plane, GeometryError> {
    let n = points.len();
    let mut count = 0usize;
    let mut sum_sq = 0.0;
    for &q in points {
        let e = plane.distance(q);
        if e <= p.ransac_distance_threshold_m {
            count += 1;
            sum_sq += e * e;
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
        (sum_sq / count as f64).sqrt()
    } else {
        0.0
    };
    Ok(Plane {
        normal: plane.normal,
        d: plane.d,
        inlier_ratio,
        rms_error_m,
    })
}

/// Points within `thr` of `plane` (inclusive).
fn inliers_of(plane: PlaneEq, points: &[Point3], thr: f64) -> impl Iterator<Item = Point3> + '_ {
    points
        .iter()
        .copied()
        .filter(move |&q| plane.distance(q) <= thr)
}
