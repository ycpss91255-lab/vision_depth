//! Robust plane fit: RANSAC over 3-point samples, then a total-least-squares
//! refinement on the RANSAC inliers.

use crate::linalg::{eigen, Sym3};
use crate::rng::SplitMix64;
use crate::vec3::{centroid, cross, dot, norm, scale, sub};
use crate::{GeometryError, Params, Plane, Point3};

/// A 3-point RANSAC sample is degenerate (duplicate or collinear points) when
/// the sine of the angle between its two edge vectors `a`, `b` is at most
/// this: `|a×b| <= DEGENERATE_SAMPLE_MAX_SIN · |a|·|b|`. Scale-free, so it
/// does not depend on the distance to the object. Not a parameter.
const DEGENERATE_SAMPLE_MAX_SIN: f64 = 1e-9;

/// The refinement inliers must spread across their main line: the middle
/// eigenvalue of their scatter matrix must exceed this fraction of the
/// largest (`λ_mid > MIN_INLIER_SPREAD_RATIO · λ_max`); otherwise they are
/// (nearly) collinear and define no unique plane. Scale-free. Not a parameter.
const MIN_INLIER_SPREAD_RATIO: f64 = 1e-9;

/// Plane `normal·p + d = 0` with a unit `normal`, without fit statistics.
#[derive(Debug, Clone, Copy)]
struct PlaneEq {
    normal: Point3,
    d: f64,
}

impl PlaneEq {
    /// Plane through three points; `None` if they are duplicate or collinear.
    fn through(a: Point3, b: Point3, c: Point3) -> Option<Self> {
        let (e1, e2) = (sub(b, a), sub(c, a));
        let n = cross(e1, e2);
        let len = norm(n);
        // Written as "not clearly non-collinear" so NaN also counts as degenerate.
        let non_collinear = len > DEGENERATE_SAMPLE_MAX_SIN * norm(e1) * norm(e2);
        if !non_collinear {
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
    let plane = least_squares(&inliers)?.facing_camera(center);
    score(plane, points, p)
}

/// Best 3-point hypothesis (most inliers) over `p.ransac_max_iterations`
/// deterministic samples seeded by `p.ransac_seed`. Ties keep the earliest;
/// a hypothesis needs at least one inlier to be kept.
/// Fails when no sample is both non-degenerate and has an inlier.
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
            "no non-degenerate 3-point sample with inliers in {} iterations over {n} points \
             (points may be collinear)",
            p.ransac_max_iterations
        ))
    })
}

/// Total least squares: the normal is the eigenvector of the smallest
/// eigenvalue of the inliers' scatter matrix; the plane passes through their
/// centroid. Fails when the inliers are (nearly) collinear, see
/// [`MIN_INLIER_SPREAD_RATIO`].
fn least_squares(pts: &[Point3]) -> Result<PlaneEq, GeometryError> {
    let c = centroid(pts);
    let mut m = Sym3::default();
    for &q in pts {
        m.add_outer(sub(q, c));
    }
    let e = eigen(&m);
    let [_, mid, max] = e.values;
    // Written as "not clearly spread" so 0 vs 0 (a single inlier) and NaN
    // also fail.
    let spread = mid > MIN_INLIER_SPREAD_RATIO * max;
    if !spread {
        return Err(GeometryError::PlaneFitFailed(format!(
            "the {} inlier points are nearly collinear: scatter eigenvalue ratio \
             mid/max = {:e} <= {:e}, so no unique plane exists",
            pts.len(),
            mid / max,
            MIN_INLIER_SPREAD_RATIO
        )));
    }
    let normal = e.smallest_vector;
    Ok(PlaneEq {
        normal,
        d: -dot(normal, c),
    })
}

/// Inlier ratio and inlier RMS of `plane` over all `points`; rejects the fit
/// if there are no inliers at all (even with `min_inlier_ratio = 0`) or the
/// ratio is below `p.min_inlier_ratio`.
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

    if count == 0 {
        return Err(GeometryError::PlaneFitFailed(format!(
            "refined plane has 0 inliers among {n} points within {} m",
            p.ransac_distance_threshold_m
        )));
    }
    let inlier_ratio = count as f64 / n as f64;
    if inlier_ratio < p.min_inlier_ratio {
        return Err(GeometryError::PlaneFitFailed(format!(
            "inlier ratio {inlier_ratio:.4} ({count}/{n}) below min_inlier_ratio {}",
            p.min_inlier_ratio
        )));
    }
    let rms_error_m = (sum_sq / count as f64).sqrt();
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CentroidSource, PlaneStatus};

    fn params(min_inlier_ratio: f64) -> Params {
        Params {
            min_depth_m: 0.1,
            max_depth_m: 10.0,
            plane_fit_enabled: true,
            min_plane_points: 3,
            ransac_distance_threshold_m: 0.01,
            ransac_max_iterations: 10,
            ransac_seed: 0,
            min_inlier_ratio,
            centroid_source: CentroidSource::AllValid,
        }
    }

    /// F: zero inliers never yields a plane, even when min_inlier_ratio = 0
    /// (ratio 0 >= 0 must not slip through as a successful fit); the reason
    /// is `PlaneStatus::NoInliers`.
    #[test]
    fn score_with_zero_inliers_is_no_inliers_even_with_min_inlier_ratio_zero() {
        // plane z = 1 (normal toward camera); every point is 1 m away from it
        let plane = PlaneEq {
            normal: Point3 {
                x: 0.0,
                y: 0.0,
                z: -1.0,
            },
            d: 1.0,
        };
        let points = [
            Point3 {
                x: 0.0,
                y: 0.0,
                z: 2.0,
            },
            Point3 {
                x: 0.1,
                y: 0.0,
                z: 2.0,
            },
            Point3 {
                x: 0.0,
                y: 0.1,
                z: 2.0,
            },
            Point3 {
                x: 0.1,
                y: 0.1,
                z: 2.0,
            },
        ];
        match score(plane, &points, &params(0.0)) {
            Err(PlaneStatus::NoInliers) => {}
            other => panic!("expected Err(NoInliers), got {other:?}"),
        }
    }
}
