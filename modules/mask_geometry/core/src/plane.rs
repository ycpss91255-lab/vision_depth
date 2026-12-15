use crate::linalg::{eigen, Sym3};
use crate::rng::SplitMix64;
use crate::vec3::{centroid, cross, dot, norm, scale, sub};
use crate::{Params, Plane, PlaneStatus, Point3};

const DEGENERATE_SAMPLE_MAX_SIN: f64 = 1e-9;

const MIN_INLIER_SPREAD_RATIO: f64 = 1e-9;

#[derive(Debug, Clone, Copy)]
struct PlaneEq {
    normal: Point3,
    d: f64,
}

impl PlaneEq {
    fn through(a: Point3, b: Point3, c: Point3) -> Option<Self> {
        let (e1, e2) = (sub(b, a), sub(c, a));
        let n = cross(e1, e2);
        let len = norm(n);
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

    fn distance(&self, q: Point3) -> f64 {
        (dot(self.normal, q) + self.d).abs()
    }
}

pub(crate) struct PlaneFit {
    pub(crate) plane: Plane,
    pub(crate) inlier_centroid: Point3,
}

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
            continue;
        };
        let count = inliers_of(h, points, thr).count();
        if count > best.map_or(0, |(_, best_count)| best_count) {
            best = Some((h, count));
        }
    }
    best.map(|(h, _)| h).ok_or(PlaneStatus::Collinear)
}

fn least_squares(pts: &[Point3]) -> Result<PlaneEq, PlaneStatus> {
    let c = centroid(pts);
    let mut m = Sym3::default();
    for &q in pts {
        m.add_outer(sub(q, c));
    }
    let e = eigen(&m);
    let [_, mid, max] = e.values;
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
            min_valid_points: 1,
            min_centroid_z_m: 0.001,
            max_centroid_z_m: 100.0,
            max_tilt_deg: 80.0,
            max_plane_rmse_m: 1.0,
            min_plane_points: 3,
            ransac_distance_threshold_m: 0.01,
            ransac_max_iterations: 10,
            ransac_seed: 0,
            min_inlier_ratio,
            centroid_source: CentroidSource::AllValid,
        }
    }

    #[test]
    fn score_with_zero_inliers_is_no_inliers_even_with_min_inlier_ratio_zero() {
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
