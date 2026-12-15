use crate::{GeometryError, Params, Plane, Point3};

impl Params {
    pub(crate) fn validate_scope(&self) -> Result<(), GeometryError> {
        let invalid = |msg: &str| Err(GeometryError::InvalidParams(msg.to_owned()));
        if self.min_valid_points == 0 {
            return invalid("min_valid_points must be >= 1");
        }
        if !self.min_centroid_z_m.is_finite() || self.min_centroid_z_m <= 0. {
            return invalid("min_centroid_z_m must be finite and > 0");
        }
        if !self.max_centroid_z_m.is_finite() || self.max_centroid_z_m < self.min_centroid_z_m {
            return invalid("max_centroid_z_m must be finite and >= min_centroid_z_m");
        }
        if !(0.0..=90.0).contains(&self.max_tilt_deg) {
            return invalid("max_tilt_deg must be in [0, 90]");
        }
        if !self.min_mask_span_m.is_finite() || self.min_mask_span_m < 0. {
            return invalid("min_mask_span_m must be finite and >= 0");
        }
        if !self.min_mask_span_sigma.is_finite() || self.min_mask_span_sigma < 0. {
            return invalid("min_mask_span_sigma must be finite and >= 0");
        }
        if !self.max_plane_rmse_m.is_finite() || self.max_plane_rmse_m < 0. {
            return invalid("max_plane_rmse_m must be finite and >= 0");
        }
        Ok(())
    }

    pub(crate) fn check_scope(&self, c: Point3, plane: Option<Plane>) -> Result<(), GeometryError> {
        check("centroid_z_m", c.z, "min", self.min_centroid_z_m, 6)?;
        check("centroid_z_m", c.z, "max", self.max_centroid_z_m, 6)?;
        if let Some(plane) = plane {
            let n = plane.normal;
            let cos = (n.x * c.x + n.y * c.y + n.z * c.z).abs() / c.x.hypot(c.y).hypot(c.z);
            check(
                "tilt_deg",
                cos.clamp(0., 1.).acos().to_degrees(),
                "max",
                self.max_tilt_deg,
                1,
            )?;
            check(
                "mask_span_m",
                plane.mask_span_m,
                "min",
                self.min_mask_span_m,
                6,
            )?;
            if plane.mask_span_m < self.min_mask_span_sigma * plane.rmse_m {
                return Err(GeometryError::OutOfScope(format!(
                    "mask_span_m {} < min_mask_span_sigma {} * plane_rmse_m {}",
                    plane.mask_span_m, self.min_mask_span_sigma, plane.rmse_m
                )));
            }
            check(
                "plane_rmse_m",
                plane.rmse_m,
                "max",
                self.max_plane_rmse_m,
                6,
            )?;
        }
        Ok(())
    }
}

fn check(
    name: &str,
    value: f64,
    bound: &str,
    limit: f64,
    mut digits: usize,
) -> Result<(), GeometryError> {
    if !value.is_finite() {
        return Err(GeometryError::OutOfScope(format!(
            "{name} {value} outside {bound}_{name} {limit:.digits$}"
        )));
    }
    let op = match bound {
        "min" if value < limit => "<",
        "max" if value > limit => ">",
        _ => return Ok(()),
    };
    while format!("{value:.digits$}") == format!("{limit:.digits$}") {
        digits += 1;
    }
    Err(GeometryError::OutOfScope(format!(
        "{name} {value:.digits$} {op} {bound}_{name} {limit:.digits$}"
    )))
}
