//! mask_geometry core: mask + aligned depth + camera intrinsics
//! -> point cloud, center point and fitted plane, in the camera frame (D25, D28).
//! Pure Rust; never imports ROS (D9).
//!
//! Entry point: [`compute`]. Failures are reported as [`GeometryError`], whose
//! `Display` text is the human-readable FAILED reason.

mod cloud;
mod linalg;
mod plane;
mod rng;
mod vec3;

use std::fmt;

use cloud::backproject;
use plane::fit_plane;
use vec3::centroid;

/// Pinhole camera intrinsics, in pixels. Only intrinsics are used; the camera
/// pose (extrinsics) belongs to the robot's tf (D28).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Intrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

/// Depth image aligned to the mask, in metres, row-major
/// (`data[v * width + u]`). `0`, NaN and ±inf mean "no reading".
#[derive(Debug, Clone, PartialEq)]
pub struct DepthImage {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

/// Object mask, row-major (`data[v * width + u]`); `true` = object pixel.
#[derive(Debug, Clone, PartialEq)]
pub struct Mask {
    pub width: usize,
    pub height: usize,
    pub data: Vec<bool>,
}

/// Algorithm parameters (D38). Check them with [`Params::validate`];
/// [`compute`] does so itself.
#[derive(Debug, Clone, PartialEq)]
pub struct Params {
    /// Valid depth is the closed interval `[min_depth_m, max_depth_m]`.
    pub min_depth_m: f64,
    pub max_depth_m: f64,
    /// Fewer valid points than this -> `TooFewValidPoints`.
    pub min_valid_points: usize,
    /// Point-to-plane distance `<=` this counts as an inlier.
    pub ransac_distance_threshold_m: f64,
    /// Number of RANSAC 3-point samples (no early exit).
    pub ransac_max_iterations: usize,
    /// Seed of the deterministic RANSAC sampler.
    pub ransac_seed: u64,
    /// In `[0, 1]`; a lower inlier ratio -> `PlaneFitFailed`.
    pub min_inlier_ratio: f64,
}

/// Point or vector in the camera frame, metres.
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
    /// Fraction of all valid points within `ransac_distance_threshold_m` of
    /// the final (refined) plane.
    pub inlier_ratio: f64,
    /// RMS point-to-plane distance of the inliers.
    pub rms_error_m: f64,
}

/// Result of [`compute`] for one object, camera frame (D25).
pub struct Geometry {
    /// Valid mask points in row-major pixel order.
    pub points: Vec<Point3>,
    /// Centroid of all valid points.
    pub center: Point3,
    pub plane: Plane,
}

/// Why [`compute`] failed (the FAILED reason). `Display` includes the
/// offending numbers.
#[derive(Debug, PartialEq)]
pub enum GeometryError {
    /// Sizes as `(width, height)`.
    SizeMismatch {
        mask: (usize, usize),
        depth: (usize, usize),
    },
    /// `data.len()` of the mask or the depth image is not `width * height`.
    /// `which` is `"mask"` or `"depth"`.
    DataLengthMismatch {
        which: &'static str,
        expected: usize,
        actual: usize,
    },
    /// A [`Params`] field is out of range; the message names it.
    InvalidParams(String),
    /// `fx`/`fy` not finite and positive, or `cx`/`cy` not finite; the
    /// message names the field and value.
    InvalidIntrinsics(String),
    /// Fewer valid depth points in the mask than `min_valid_points`.
    TooFewValidPoints {
        found: usize,
        required: usize,
    },
    /// RANSAC found no usable sample, the inliers are (nearly) collinear,
    /// there are no inliers, or the inlier ratio is below `min_inlier_ratio`.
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
            GeometryError::DataLengthMismatch {
                which,
                expected,
                actual,
            } => write!(
                f,
                "{which} data length {actual} does not match width*height {expected}"
            ),
            GeometryError::InvalidParams(msg) => write!(f, "invalid parameters: {msg}"),
            GeometryError::InvalidIntrinsics(msg) => write!(f, "invalid intrinsics: {msg}"),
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
    /// Reject out-of-range values with [`GeometryError::InvalidParams`]:
    /// `0 <= min_depth_m < max_depth_m`, `min_valid_points >= 3`,
    /// `ransac_distance_threshold_m > 0`, `ransac_max_iterations >= 1`,
    /// `min_inlier_ratio` in `[0, 1]`. NaN is rejected everywhere.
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

/// Reject intrinsics that would make back-projection non-finite.
fn validate_intrinsics(k: &Intrinsics) -> Result<(), GeometryError> {
    for (name, f) in [("fx", k.fx), ("fy", k.fy)] {
        if !(f.is_finite() && f > 0.0) {
            return Err(GeometryError::InvalidIntrinsics(format!(
                "{name} {f} must be finite and > 0"
            )));
        }
    }
    for (name, c) in [("cx", k.cx), ("cy", k.cy)] {
        if !c.is_finite() {
            return Err(GeometryError::InvalidIntrinsics(format!(
                "{name} {c} must be finite"
            )));
        }
    }
    Ok(())
}

/// `data.len()` must equal `width * height` (checked before any indexing).
fn check_len(
    which: &'static str,
    width: usize,
    height: usize,
    actual: usize,
) -> Result<(), GeometryError> {
    // checked_mul: an overflowing width*height can never match a real Vec.
    match width.checked_mul(height) {
        Some(expected) if expected == actual => Ok(()),
        expected => Err(GeometryError::DataLengthMismatch {
            which,
            expected: expected.unwrap_or(usize::MAX),
            actual,
        }),
    }
}

/// Compute the geometry of one masked object.
///
/// Steps:
/// 1. validate `p` ([`GeometryError::InvalidParams`]);
/// 2. validate `k` ([`GeometryError::InvalidIntrinsics`]);
/// 3. check that mask and depth have the same `(width, height)`
///    ([`GeometryError::SizeMismatch`]) and that each `data.len()` is
///    `width * height` ([`GeometryError::DataLengthMismatch`]); nothing is
///    indexed before this, so malformed input never panics;
/// 4. back-project the masked pixels with valid depth (finite, non-zero, in
///    `[min_depth_m, max_depth_m]`) into camera-frame points;
/// 5. require at least `min_valid_points` of them
///    ([`GeometryError::TooFewValidPoints`]);
/// 6. `center` = centroid of all valid points;
/// 7. fit a plane with RANSAC + least-squares refinement, normal facing the
///    camera ([`GeometryError::PlaneFitFailed`] when the points are (nearly)
///    collinear, there are no inliers, or the inlier ratio is below
///    `min_inlier_ratio`).
///
/// Deterministic: the same inputs and `ransac_seed` give bit-identical output.
pub fn compute(
    mask: &Mask,
    depth: &DepthImage,
    k: &Intrinsics,
    p: &Params,
) -> Result<Geometry, GeometryError> {
    p.validate()?;
    validate_intrinsics(k)?;
    if (mask.width, mask.height) != (depth.width, depth.height) {
        return Err(GeometryError::SizeMismatch {
            mask: (mask.width, mask.height),
            depth: (depth.width, depth.height),
        });
    }
    check_len("mask", mask.width, mask.height, mask.data.len())?;
    check_len("depth", depth.width, depth.height, depth.data.len())?;

    let points = backproject(mask, depth, k, p);
    if points.len() < p.min_valid_points {
        return Err(GeometryError::TooFewValidPoints {
            found: points.len(),
            required: p.min_valid_points,
        });
    }

    let center = centroid(&points);
    let plane = fit_plane(&points, center, p)?;
    Ok(Geometry {
        points,
        center,
        plane,
    })
}
