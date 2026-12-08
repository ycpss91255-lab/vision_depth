//! mask_geometry core: mask + aligned depth + camera intrinsics
//! -> point cloud, centroid and (optional) fitted plane, in the camera frame
//! (D25, D28).
//! Pure Rust; never imports ROS (D9).
//!
//! Entry point: [`compute`]. Failures are reported as [`GeometryError`], whose
//! `Display` text is the human-readable FAILED reason. FAILED is reserved for
//! bad input and "no valid depth point"; a plane that cannot be fitted is not
//! a failure, see [`PlaneStatus`].

mod cloud;
mod input;
mod linalg;
mod plane;
mod rng;
mod vec3;

use std::fmt;

use cloud::backproject;
use input::check_inputs;
use plane::{face_camera, fit_plane};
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

/// Which points [`Geometry::centroid`] is the centroid of (D38, G1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CentroidSource {
    /// All valid points in the mask, outliers included (suggested default).
    AllValid,
    /// The inliers of the fitted plane; falls back to [`AllValid`] when no
    /// plane is reported.
    ///
    /// [`AllValid`]: CentroidSource::AllValid
    PlaneInliers,
}

/// Algorithm parameters (D38). Check them with [`Params::validate`];
/// [`compute`] does so itself.
#[derive(Debug, Clone, PartialEq)]
pub struct Params {
    /// Valid depth is the closed interval `[min_depth_m, max_depth_m]`.
    pub min_depth_m: f64,
    pub max_depth_m: f64,
    /// `false` -> no plane fit; `plane = None`, status [`PlaneStatus::Disabled`].
    pub plane_fit_enabled: bool,
    /// `>= 3`. Fewer valid points than this -> no plane,
    /// [`PlaneStatus::TooFewPoints`].
    pub min_plane_points: usize,
    /// Point-to-plane distance `<=` this counts as an inlier.
    pub ransac_distance_threshold_m: f64,
    /// Number of RANSAC 3-point samples (no early exit).
    pub ransac_max_iterations: usize,
    /// Seed of the deterministic RANSAC sampler.
    pub ransac_seed: u64,
    /// In `[0, 1]`; a lower inlier ratio -> no plane,
    /// [`PlaneStatus::LowInlierRatio`].
    pub min_inlier_ratio: f64,
    /// Which points the centroid is computed from.
    pub centroid_source: CentroidSource,
}

/// Point or vector in the camera frame, metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Plane `normal·p + d = 0`; `normal` is unit length and faces the camera
/// (`normal·centroid < 0`, with the reported [`Geometry::centroid`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub normal: Point3,
    pub d: f64,
    /// Fraction of all valid points within `ransac_distance_threshold_m` of
    /// the final (refined) plane.
    pub inlier_ratio: f64,
    /// RMS point-to-plane distance of the inliers, metres.
    pub rmse_m: f64,
}

/// Whether [`Geometry::plane`] was computed, and if not, why.
/// `Fitted` exactly when `plane` is `Some`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlaneStatus {
    /// A plane was fitted and passed the quality checks.
    Fitted,
    /// `plane_fit_enabled` is `false`.
    Disabled,
    /// Fewer valid points than `min_plane_points`.
    TooFewPoints { found: usize, required: usize },
    /// No non-degenerate RANSAC sample, or the refinement inliers are
    /// (nearly) collinear: no unique plane.
    Collinear,
    /// The refined plane has no inliers at all.
    NoInliers,
    /// The refined plane's inlier ratio is below `min_inlier_ratio`.
    LowInlierRatio { ratio: f64, min: f64 },
}

/// Result of [`compute`] for one object, camera frame (D25).
pub struct Geometry {
    /// All valid mask points (outliers included) in row-major pixel order.
    pub points: Vec<Point3>,
    /// Centroid of the points named by `centroid_source`.
    pub centroid: Point3,
    /// The source actually used: `PlaneInliers` was requested and a plane was
    /// fitted, otherwise `AllValid`.
    pub centroid_source: CentroidSource,
    /// The fitted plane; `None` when not computed (the ROS layer reports NaN).
    pub plane: Option<Plane>,
    pub plane_status: PlaneStatus,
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
    /// No masked pixel has a valid depth, so there is no centroid.
    /// `masked_pixels` is the number of `true` mask pixels.
    NoValidDepth { masked_pixels: usize },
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
            GeometryError::NoValidDepth { masked_pixels } => write!(
                f,
                "no valid depth point in mask ({masked_pixels} masked pixels)"
            ),
        }
    }
}

impl std::error::Error for GeometryError {}

impl Params {
    /// Reject out-of-range values with [`GeometryError::InvalidParams`]:
    /// `0 <= min_depth_m < max_depth_m`, `min_plane_points >= 3`,
    /// `ransac_distance_threshold_m > 0`, `ransac_max_iterations >= 1`,
    /// `min_inlier_ratio` in `[0, 1]`. NaN is rejected everywhere.
    pub fn validate(&self) -> Result<(), GeometryError> {
        let invalid = |msg: String| Err(GeometryError::InvalidParams(msg));
        // Every float check rejects NaN explicitly.
        if self.min_depth_m.is_nan() || self.min_depth_m < 0.0 {
            return invalid(format!("min_depth_m {} must be >= 0", self.min_depth_m));
        }
        // min_depth_m is known to be a number here.
        if self.max_depth_m.is_nan() || self.max_depth_m <= self.min_depth_m {
            return invalid(format!(
                "max_depth_m {} must be > min_depth_m {}",
                self.max_depth_m, self.min_depth_m
            ));
        }
        // Checked even when plane_fit_enabled is false.
        if self.min_plane_points < 3 {
            return invalid(format!(
                "min_plane_points {} must be >= 3",
                self.min_plane_points
            ));
        }
        if self.ransac_distance_threshold_m.is_nan() || self.ransac_distance_threshold_m <= 0.0 {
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
///    `[min_depth_m, max_depth_m]`) into camera-frame points; none at all ->
///    [`GeometryError::NoValidDepth`];
/// 5. plane: `Disabled` if `plane_fit_enabled` is false, else `TooFewPoints`
///    below `min_plane_points`, else RANSAC + least-squares refinement
///    (`Collinear`, `NoInliers` or `LowInlierRatio` when no plane is
///    reported). None of these is an error;
/// 6. centroid: of the refined plane's inliers if `PlaneInliers` is requested
///    and a plane was fitted, otherwise of all valid points;
/// 7. orient the plane normal toward the camera (`normal·centroid < 0`).
///
/// Deterministic: the same inputs and `ransac_seed` give bit-identical output.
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

    let geometry = match fit {
        Ok(fit) => {
            let (centroid, centroid_source) = match p.centroid_source {
                CentroidSource::PlaneInliers => (fit.inlier_centroid, CentroidSource::PlaneInliers),
                CentroidSource::AllValid => (centroid(&points), CentroidSource::AllValid),
            };
            Geometry {
                plane: Some(face_camera(fit.plane, centroid)),
                plane_status: PlaneStatus::Fitted,
                centroid,
                centroid_source,
                points,
            }
        }
        Err(status) => Geometry {
            centroid: centroid(&points),
            centroid_source: CentroidSource::AllValid,
            plane: None,
            plane_status: status,
            points,
        },
    };
    Ok(geometry)
}
