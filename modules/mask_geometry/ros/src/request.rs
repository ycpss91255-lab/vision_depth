//! One request: a paired Frame + SegmentationResult -> ObjectGeometryArray,
//! plus the objects that were skipped.
//!
//! An object whose mask cannot be used (not mono8, size differs from the
//! depth image, no valid depth inside it) is skipped and listed; the others
//! are output as usual. The request fails (no message; the step reports
//! FAILED with the failure's text) when there is no instance, every object
//! was skipped, the request_ids differ, or the frame itself is unusable
//! (depth encoding, intrinsics).

use std::fmt;

use mask_geometry_core::{compute, GeometryError, Params};
use ros_env::vision_interfaces::msg::{Frame, ObjectGeometryArray, SegmentationResult};

use crate::convert::{self, ConvertError};

/// An object left out of the array, and why (`reason`: the error text).
#[derive(Debug, Clone, PartialEq)]
pub struct Skipped {
    pub prompt_name: String,
    pub instance_id: u32,
    pub reason: String,
}

/// The result of a request that is DONE.
#[derive(Debug, Clone)]
pub struct RequestOutput {
    pub array: ObjectGeometryArray,
    pub skipped: Vec<Skipped>,
}

/// Why a request is FAILED; `Display` is the StepStatus.detail text.
#[derive(Debug, PartialEq)]
pub enum RequestFailure {
    RequestIdMismatch { frame: String, segmentation: String },
    NoInstance,
    AllSkipped(Vec<Skipped>),
    Depth(ConvertError),
    Geometry(GeometryError),
}

impl fmt::Display for RequestFailure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RequestFailure::RequestIdMismatch {
                frame,
                segmentation,
            } => write!(
                f,
                "frame request_id '{frame}' does not match segmentation request_id '{segmentation}'"
            ),
            RequestFailure::NoInstance => f.write_str("segmentation result has no instance"),
            RequestFailure::AllSkipped(skipped) => {
                write!(f, "every object skipped: {}", list(skipped))
            }
            RequestFailure::Depth(e) => write!(f, "{e}"),
            RequestFailure::Geometry(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for RequestFailure {}

/// Process one paired request.
pub fn process_request(
    frame: &Frame,
    seg: &SegmentationResult,
    params: &Params,
) -> Result<RequestOutput, RequestFailure> {
    if frame.header.request_id != seg.header.request_id {
        return Err(RequestFailure::RequestIdMismatch {
            frame: frame.header.request_id.clone(),
            segmentation: seg.header.request_id.clone(),
        });
    }
    if seg.instances.is_empty() {
        return Err(RequestFailure::NoInstance);
    }
    let depth = convert::depth_image(&frame.depth).map_err(RequestFailure::Depth)?;
    let k = convert::intrinsics(&frame.camera_info);

    let mut geometries = Vec::new();
    let mut skipped = Vec::new();
    for inst in &seg.instances {
        let skip = |reason: String| Skipped {
            prompt_name: seg.prompt_name.clone(),
            instance_id: inst.instance_id,
            reason,
        };
        let mask = match convert::mask(&inst.mask) {
            Ok(m) => m,
            Err(e) => {
                skipped.push(skip(e.to_string()));
                continue;
            }
        };
        match compute(&mask, &depth, &k, params) {
            Ok(g) => geometries.push(convert::object_geometry(
                &seg.header,
                &seg.prompt_name,
                inst.instance_id,
                &g,
            )),
            Err(
                e @ (GeometryError::NoValidDepth { .. }
                | GeometryError::SizeMismatch { .. }
                | GeometryError::DataLengthMismatch { .. }),
            ) => skipped.push(skip(e.to_string())),
            // Parameters or intrinsics: the whole request is unusable.
            Err(e) => return Err(RequestFailure::Geometry(e)),
        }
    }
    if geometries.is_empty() {
        return Err(RequestFailure::AllSkipped(skipped));
    }
    Ok(RequestOutput {
        array: ObjectGeometryArray {
            header: seg.header.clone(),
            geometries,
        },
        skipped,
    })
}

/// StepStatus.detail of a DONE step: "" when nothing was skipped, else
/// "skipped <n> object(s): <prompt>/<id>: <reason>; ...".
pub fn skipped_detail(skipped: &[Skipped]) -> String {
    match skipped.len() {
        0 => String::new(),
        1 => format!("skipped 1 object: {}", list(skipped)),
        n => format!("skipped {n} objects: {}", list(skipped)),
    }
}

fn list(skipped: &[Skipped]) -> String {
    skipped
        .iter()
        .map(|s| format!("{}/{}: {}", s.prompt_name, s.instance_id, s.reason))
        .collect::<Vec<_>>()
        .join("; ")
}
