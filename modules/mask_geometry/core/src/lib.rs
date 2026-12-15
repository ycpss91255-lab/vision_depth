mod cloud;
mod input;
mod linalg;
mod plane;
mod rng;
mod scope;
mod vec3;

use std::fmt;

use cloud::backproject;
use input::check_inputs;
use plane::{face_camera, fit_plane};
use vec3::centroid;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Intrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DepthImage {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Mask {
    pub width: usize,
    pub height: usize,
    pub data: Vec<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CentroidSource {
    AllValid,
    PlaneInliers,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Params {
    pub min_depth_m: f64,
    pub max_depth_m: f64,
    pub plane_fit_enabled: bool,
    pub min_valid_points: usize,
    pub min_centroid_z_m: f64,
    pub max_centroid_z_m: f64,
    pub max_tilt_deg: f64,
    pub max_plane_rmse_m: f64,
    pub min_mask_span_m: f64,
    pub min_mask_span_sigma: f64,
    pub min_plane_points: usize,
    pub ransac_distance_threshold_m: f64,
    pub ransac_distance_sigma_multiplier: f64,
    pub ransac_max_distance_m: f64,
    pub ransac_max_iterations: usize,
    pub ransac_seed: u64,
    pub min_inlier_ratio: f64,
    pub centroid_source: CentroidSource,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub normal: Point3,
    pub d: f64,
    pub inlier_ratio: f64,
    pub rmse_m: f64,
    pub sigma_perp_m: f64,
    pub inlier_distance_m: f64,
    pub inlier_count: usize,
    pub mask_span_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlaneStatus {
    Fitted,
    Disabled,
    TooFewPoints { found: usize, required: usize },
    Collinear,
    NoInliers,
    LowInlierRatio { ratio: f64, min: f64 },
}

pub struct Geometry {
    pub points: Vec<Point3>,
    pub centroid: Point3,
    pub centroid_source: CentroidSource,
    pub plane: Option<Plane>,
    pub plane_status: PlaneStatus,
}

#[derive(Debug, PartialEq)]
pub enum GeometryError {
    SizeMismatch {
        mask: (usize, usize),
        depth: (usize, usize),
    },
    DataLengthMismatch {
        which: &'static str,
        expected: usize,
        actual: usize,
    },
    InvalidParams(String),
    OutOfScope(String),
    InvalidIntrinsics(String),
    NoValidDepth {
        masked_pixels: usize,
    },
}

impl fmt::Display for GeometryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GeometryError::SizeMismatch { mask, depth } => write!(
                f,
                "mask size {}x{} does not match depth size {}x{}",
                mask.0, mask.1, depth.0, depth.1
            ),
            GeometryError::DataLengthMismatch {
                which,
                expected,
                actual,
            } => write!(
                f,
                "{which} data length {actual} does not match width*height {expected}"
            ),
            GeometryError::InvalidParams(msg) => write!(f, "invalid parameters: {msg}"),
            GeometryError::OutOfScope(msg) => f.write_str(msg),
            GeometryError::InvalidIntrinsics(msg) => write!(f, "invalid intrinsics: {msg}"),
            GeometryError::NoValidDepth { masked_pixels } => write!(
                f,
                "no valid depth point in mask ({masked_pixels} masked pixels)"
            ),
        }
    }
}

impl std::error::Error for GeometryError {}

impl Params {
    pub fn validate(&self) -> Result<(), GeometryError> {
        self.validate_scope()?;
        let invalid = |msg: String| Err(GeometryError::InvalidParams(msg));
        if self.min_depth_m.is_nan() || self.min_depth_m < 0.0 {
            return invalid(format!("min_depth_m {} must be >= 0", self.min_depth_m));
        }
        if self.max_depth_m.is_nan() || self.max_depth_m <= self.min_depth_m {
            return invalid(format!(
                "max_depth_m {} must be > min_depth_m {}",
                self.max_depth_m, self.min_depth_m
            ));
        }
        if self.min_plane_points < 3 {
            return invalid(format!(
                "min_plane_points {} must be >= 3",
                self.min_plane_points
            ));
        }
        if !self.ransac_distance_threshold_m.is_finite() || self.ransac_distance_threshold_m <= 0.0
        {
            return invalid(format!(
                "ransac_distance_threshold_m {} must be finite and > 0",
                self.ransac_distance_threshold_m
            ));
        }
        if !self.ransac_distance_sigma_multiplier.is_finite()
            || self.ransac_distance_sigma_multiplier <= 0.0
        {
            return invalid("ransac_distance_sigma_multiplier must be finite and > 0".into());
        }
        if !self.ransac_max_distance_m.is_finite()
            || self.ransac_max_distance_m < self.ransac_distance_threshold_m
        {
            return invalid(
                "ransac_max_distance_m must be finite and >= ransac_distance_threshold_m".into(),
            );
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

pub fn compute(
    mask: &Mask,
    depth: &DepthImage,
    k: &Intrinsics,
    p: &Params,
) -> Result<Geometry, GeometryError> {
    p.validate()?;
    check_inputs(mask, depth, k)?;

    let points = backproject(mask, depth, k, p);
    if points.is_empty() {
        return Err(GeometryError::NoValidDepth {
            masked_pixels: mask.data.iter().filter(|&&m| m).count(),
        });
    }

    if points.len() < p.min_valid_points {
        return Err(GeometryError::OutOfScope(format!(
            "valid_points {} < min_valid_points {}",
            points.len(),
            p.min_valid_points
        )));
    }

    let fit = if !p.plane_fit_enabled {
        Err(PlaneStatus::Disabled)
    } else if points.len() < p.min_plane_points {
        Err(PlaneStatus::TooFewPoints {
            found: points.len(),
            required: p.min_plane_points,
        })
    } else {
        fit_plane(&points, p)
    };

    let (fit, plane_status) = match fit {
        Ok(fit) => (Some(fit), PlaneStatus::Fitted),
        Err(status) => (None, status),
    };

    let (centroid, centroid_source) = match (p.centroid_source, &fit) {
        (CentroidSource::PlaneInliers, Some(fit)) => {
            (fit.inlier_centroid, CentroidSource::PlaneInliers)
        }
        _ => (centroid(&points), CentroidSource::AllValid),
    };

    p.check_scope(centroid, fit.as_ref().map(|f| f.plane))?;

    Ok(Geometry {
        plane: fit.map(|fit| face_camera(fit.plane, centroid)),
        plane_status,
        centroid,
        centroid_source,
        points,
    })
}
