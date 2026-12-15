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
    let first = fit_once(points, p, p.ransac_max_distance_m)?;
    let sigma_perp_m = first.sigma_perp();
    let thr = (p.ransac_distance_sigma_multiplier * sigma_perp_m)
        .clamp(p.ransac_distance_threshold_m, p.ransac_max_distance_m);
    let fit = if thr == p.ransac_max_distance_m {
        first
    } else {
        fit_once(points, p, thr)?
    };
    let inlier_centroid = centroid(&fit.inliers);
    let normal = fit.eq.normal;
    let plane = Plane {
        normal,
        d: fit.eq.d,
        inlier_ratio: fit.inliers.len() as f64 / points.len() as f64,
        rmse_m: fit.rmse_m,
        sigma_perp_m,
        inlier_distance_m: thr,
        inlier_count: fit.inliers.len(),
        mask_span_m: mask_span(&fit.inliers, inlier_centroid, normal),
    };
    Ok(PlaneFit {
        plane,
        inlier_centroid,
    })
}

#[derive(Debug)]
struct Consensus {
    eq: PlaneEq,
    inliers: Vec<Point3>,
    rmse_m: f64,
}

impl Consensus {
    fn sigma_perp(&self) -> f64 {
        let mut residuals: Vec<_> = self
            .inliers
            .iter()
            .map(|&q| dot(self.eq.normal, q) + self.eq.d)
            .collect();
        let center = median(&mut residuals);
        for r in &mut residuals {
            *r = (*r - center).abs();
        }
        median(&mut residuals) / 0.674_489_750_196_081_7
    }
}

fn median(values: &mut [f64]) -> f64 {
    let n = values.len();
    let (lower, mid, _) = values.select_nth_unstable_by(n / 2, f64::total_cmp);
    if n % 2 == 1 {
        *mid
    } else {
        (*mid + lower.iter().copied().fold(f64::NEG_INFINITY, f64::max)) * 0.5
    }
}

fn mask_span(points: &[Point3], center: Point3, n: Point3) -> f64 {
    let tangent = if n.x.abs() > n.z.abs() {
        Point3 {
            x: -n.y,
            y: n.x,
            z: 0.,
        }
    } else {
        Point3 {
            x: 0.,
            y: -n.z,
            z: n.y,
        }
    };
    let u = scale(tangent, 1. / norm(tangent));
    let v = cross(n, u);
    let (mut xx, mut xy, mut yy) = (0., 0., 0.);
    for &point in points {
        let delta = sub(point, center);
        let (x, y) = (dot(u, delta), dot(v, delta));
        xx += x * x;
        xy += x * y;
        yy += y * y;
    }
    let lambda = (xx + yy - (xx - yy).hypot(2. * xy)) / (2. * points.len() as f64);
    if !lambda.is_finite() {
        return f64::NAN;
    }
    (12. * lambda.max(0.)).sqrt()
}

fn fit_once(points: &[Point3], p: &Params, thr: f64) -> Result<Consensus, PlaneStatus> {
    let hypothesis = ransac(points, p, thr)?;
    let inliers: Vec<_> = inliers_of(hypothesis, points, thr).collect();
    let refined = least_squares(&inliers)?;
    score(refined, points, p, thr)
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

fn ransac(points: &[Point3], p: &Params, thr: f64) -> Result<PlaneEq, PlaneStatus> {
    let n = points.len();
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

fn score(
    plane: PlaneEq,
    points: &[Point3],
    p: &Params,
    thr: f64,
) -> Result<Consensus, PlaneStatus> {
    let n = points.len();
    let mut inliers = Vec::new();
    let mut sum_sq = 0.0;
    for &q in points {
        let e = plane.distance(q);
        if e <= thr {
            inliers.push(q);
            sum_sq += e * e;
        }
    }

    let count = inliers.len();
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
    Ok(Consensus {
        eq: plane,
        inliers,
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
            min_mask_span_m: 0.0,
            min_mask_span_sigma: 0.0,
            min_plane_points: 3,
            ransac_distance_threshold_m: 0.01,
            ransac_distance_sigma_multiplier: 3.0,
            ransac_max_distance_m: 0.015,
            ransac_max_iterations: 10,
            ransac_seed: 0,
            min_inlier_ratio,
            centroid_source: CentroidSource::AllValid,
        }
    }

    #[test]
    fn mad_centers_signed_residuals_and_averages_middle_values() {
        let fit = Consensus {
            eq: PlaneEq {
                normal: Point3 {
                    x: 0.,
                    y: 0.,
                    z: 1.,
                },
                d: -5.,
            },
            inliers: [1., 2., 6., 20.]
                .map(|z| Point3 { x: 0., y: 0., z })
                .to_vec(),
            rmse_m: 0.,
        };
        assert!((fit.sigma_perp() - 2.5 * 1.4826022185).abs() < 1e-9);
        assert_eq!(median(&mut [2., -1., 8.]), 2.);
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
        match score(plane, &points, &params(0.0), 0.01) {
            Err(PlaneStatus::NoInliers) => {}
            other => panic!("expected Err(NoInliers), got {other:?}"),
        }
    }
}
