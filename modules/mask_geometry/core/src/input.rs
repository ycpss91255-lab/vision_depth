//! Input checks done by `compute` before any pixel is indexed, so malformed
//! input becomes a `GeometryError` instead of a panic.

use crate::{DepthImage, GeometryError, Intrinsics, Mask};

/// Check, in this order: intrinsics, mask/depth `(width, height)` agreement,
/// then each `data.len() == width * height` (mask first, then depth).
pub(crate) fn check_inputs(
    mask: &Mask,
    depth: &DepthImage,
    k: &Intrinsics,
) -> Result<(), GeometryError> {
    check_intrinsics(k)?;
    if (mask.width, mask.height) != (depth.width, depth.height) {
        return Err(GeometryError::SizeMismatch {
            mask: (mask.width, mask.height),
            depth: (depth.width, depth.height),
        });
    }
    check_data_len("mask", mask.width, mask.height, mask.data.len())?;
    check_data_len("depth", depth.width, depth.height, depth.data.len())
}

/// `fx`, `fy` must be finite and positive; `cx`, `cy` only finite (a principal
/// point outside the image is allowed). Anything else would make
/// back-projection non-finite.
fn check_intrinsics(k: &Intrinsics) -> Result<(), GeometryError> {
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

/// `actual` (a `data.len()`) must equal `width * height`.
fn check_data_len(
    which: &'static str,
    width: usize,
    height: usize,
    actual: usize,
) -> Result<(), GeometryError> {
    // An overflowing width*height can never match a real Vec; report it as
    // usize::MAX.
    match width.checked_mul(height) {
        Some(expected) if expected == actual => Ok(()),
        expected => Err(GeometryError::DataLengthMismatch {
            which,
            expected: expected.unwrap_or(usize::MAX),
            actual,
        }),
    }
}
