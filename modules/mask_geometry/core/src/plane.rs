//! Robust plane fit: RANSAC over 3-point samples, then a total-least-squares
//! refinement on the RANSAC inliers.

use crate::linalg::{eigen, Sym3};
use crate::rng::SplitMix64;
use crate::vec3::{centroid, cross, dot, norm, scale, sub};
use crate::{Params, Plane, PlaneStatus, Point3};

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
}

/// A successful plane fit: the refined plane (normal sign not yet chosen, see
/// [`face_camera`]) and the centroid of its inliers.
pub(crate) struct PlaneFit {
    pub(crate) plane: Plane,
    pub(crate) inlier_centroid: Point3,
}

/// Fit a plane to `points` (`compute` guarantees at least
/// `p.min_plane_points >= 3` of them).
///
/// RANSAC, then least-squares refinement on the RANSAC inliers, then scoring
/// of the refined plane against all points. Returns the reason as a
/// [`PlaneStatus`] when no plane can be reported: `Collinear` (no
/// non-degenerate RANSAC sample, or nearly collinear refinement inliers),
/// `NoInliers`, or `LowInlierRatio`.
pub(crate) fn fit_plane(points: &[Point3], p: &Params) -> Result<PlaneFit, PlaneStatus> {
    let thr = p.ransac_distance_threshold_m;
    let hypothesis = ransac(points, p)?;
    let inliers: Vec<Point3> = inliers_of(hypothesis, points, thr).collect();
    let refined = least_squares(&inliers)?;
    let plane = score(refined, points, p)?;
    let final_inliers: Vec<Point3> = inliers_of(refined, points, thr).collect();
    Ok(PlaneFit {
        plane,
        inlier_centroid: centroid(&final_inliers),
    })
}

/// Flip `plane` if needed so that `normal·toward < 0`, i.e. the normal points
/// from `toward` back to the camera origin.
pub(crate) fn face_camera(plane: Plane, toward: Point3) -> Plane {
    if dot(plane.normal, toward) > 0.0 {
        Plane {
            normal: scale(plane.normal, -1.0),
            d: -plane.d,
            ..plane
        }
    } else {
        plane
    }
}

/// Best 3-point hypothesis (most inliers) over `p.ransac_max_iterations`
/// deterministic samples seeded by `p.ransac_seed`. Ties keep the earliest;
/// a hypothesis needs at least one inlier to be kept.
/// `Collinear` when no sample is both non-degenerate and has an inlier.
fn ransac(points: &[Point3], p: &Params) -> Result<PlaneEq, PlaneStatus> {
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
    best.map(|(h, _)| h).ok_or(PlaneStatus::Collinear)
}

/// Total least squares: the normal is the eigenvector of the smallest
/// eigenvalue of the inliers' scatter matrix; the plane passes through their
/// centroid. `Collinear` when the inliers are (nearly) collinear, see
/// [`MIN_INLIER_SPREAD_RATIO`].
fn least_squares(pts: &[Point3]) -> Result<PlaneEq, PlaneStatus> {
    let c = centroid(pts);
    let mut m = Sym3::default();
    for &q in pts {
        m.add_outer(sub(q, c));
    }
    let e = eigen(&m);
    let [_, mid, max] = e.values;
    // Written as "not clearly spread" so 0 vs 0 (a single inlier) and NaN
    // also count as collinear.
    let spread = mid > MIN_INLIER_SPREAD_RATIO * max;
    if !spread {
        return Err(PlaneStatus::Collinear);
    }
    let normal = e.smallest_vector;
    Ok(PlaneEq {
        normal,
        d: -dot(normal, c),
    })
}

/// Inlier ratio and inlier RMS of `plane` over all `points`. `NoInliers` if
/// there are no inliers at all (even with `min_inlier_ratio = 0`),
/// `LowInlierRatio` if the ratio is below `p.min_inlier_ratio`.
fn score(plane: PlaneEq, points: &[Point3], p: &Params) -> Result<Plane, PlaneStatus> {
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
        return Err(PlaneStatus::NoInliers);
    }
    let inlier_ratio = count as f64 / n as f64;
    if inlier_ratio < p.min_inlier_ratio {
        return Err(PlaneStatus::LowInlierRatio {
            ratio: inlier_ratio,
            min: p.min_inlier_ratio,
        });
    }
    Ok(Plane {
        normal: plane.normal,
        d: plane.d,
        inlier_ratio,
        rmse_m: (sum_sq / count as f64).sqrt(),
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
