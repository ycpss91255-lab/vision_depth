//! Minimal 3-vector helpers on [`Point3`] (kept private so the public API
//! stays a plain data struct).

use crate::Point3;

pub(crate) fn sub(a: Point3, b: Point3) -> Point3 {
    Point3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}

pub(crate) fn scale(a: Point3, s: f64) -> Point3 {
    Point3 {
        x: a.x * s,
        y: a.y * s,
        z: a.z * s,
    }
}

pub(crate) fn dot(a: Point3, b: Point3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

pub(crate) fn cross(a: Point3, b: Point3) -> Point3 {
    Point3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

pub(crate) fn norm(a: Point3) -> f64 {
    dot(a, a).sqrt()
}

/// Arithmetic mean of `pts`. Callers guarantee `pts` is non-empty.
pub(crate) fn centroid(pts: &[Point3]) -> Point3 {
    let len = pts.len() as f64;
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for q in pts {
        x += q.x;
        y += q.y;
        z += q.z;
    }
    Point3 {
        x: x / len,
        y: y / len,
        z: z / len,
    }
}
