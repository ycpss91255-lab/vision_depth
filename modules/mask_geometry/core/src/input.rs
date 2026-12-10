use crate::{DepthImage, GeometryError, Intrinsics, Mask};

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

fn check_data_len(
    which: &'static str,
    width: usize,
    height: usize,
    actual: usize,
) -> Result<(), GeometryError> {
    match width.checked_mul(height) {
        Some(expected) if expected == actual => Ok(()),
        expected => Err(GeometryError::DataLengthMismatch {
            which,
            expected: expected.unwrap_or(usize::MAX),
            actual,
        }),
    }
}
