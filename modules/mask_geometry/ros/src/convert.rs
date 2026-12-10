use std::fmt;

use mask_geometry_core::{DepthImage, Geometry, Intrinsics, Mask};
use ros_env::geometry_msgs::msg::Point;
use ros_env::sensor_msgs::msg::{CameraInfo, Image, PointCloud2, PointField};
use ros_env::shape_msgs::msg::Plane;
use ros_env::std_msgs::msg::Header;
use ros_env::vision_interfaces::msg::{ObjectGeometry, RequestHeader};

#[derive(Debug, Clone, PartialEq)]
pub enum ConvertError {
    Encoding {
        what: &'static str,
        encoding: String,
        expected: &'static str,
    },
    Step {
        what: &'static str,
        step: u32,
        row_bytes: usize,
    },
    DataLength {
        what: &'static str,
        expected: usize,
        actual: usize,
    },
}

impl fmt::Display for ConvertError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ConvertError::Encoding {
                what,
                encoding,
                expected,
            } => write!(
                f,
                "{what} image: unsupported encoding '{encoding}' (expected {expected})"
            ),
            ConvertError::Step {
                what,
                step,
                row_bytes,
            } => write!(
                f,
                "{what} image: step {step} is smaller than a row ({row_bytes} bytes)"
            ),
            ConvertError::DataLength {
                what,
                expected,
                actual,
            } => write!(
                f,
                "{what} image: data has {actual} bytes, step * height needs {expected}"
            ),
        }
    }
}

impl std::error::Error for ConvertError {}

pub fn depth_image(img: &Image) -> Result<DepthImage, ConvertError> {
    let big = img.is_bigendian != 0;
    let data = match img.encoding.as_str() {
        "16UC1" => rows(img, "depth", 2)?
            .flat_map(|row| row.chunks_exact(2))
            .map(|b| {
                let mm = if big {
                    u16::from_be_bytes([b[0], b[1]])
                } else {
                    u16::from_le_bytes([b[0], b[1]])
                };
                (f64::from(mm) / 1000.0) as f32
            })
            .collect(),
        "32FC1" => rows(img, "depth", 4)?
            .flat_map(|row| row.chunks_exact(4))
            .map(|b| {
                let b = [b[0], b[1], b[2], b[3]];
                if big {
                    f32::from_be_bytes(b)
                } else {
                    f32::from_le_bytes(b)
                }
            })
            .collect(),
        other => {
            return Err(ConvertError::Encoding {
                what: "depth",
                encoding: other.to_string(),
                expected: "16UC1 | 32FC1",
            })
        }
    };
    Ok(DepthImage {
        width: img.width as usize,
        height: img.height as usize,
        data,
    })
}

pub fn mask(img: &Image) -> Result<Mask, ConvertError> {
    if img.encoding != "mono8" {
        return Err(ConvertError::Encoding {
            what: "mask",
            encoding: img.encoding.clone(),
            expected: "mono8",
        });
    }
    let data = rows(img, "mask", 1)?
        .flat_map(|row| row.iter().map(|&v| v != 0))
        .collect();
    Ok(Mask {
        width: img.width as usize,
        height: img.height as usize,
        data,
    })
}

fn rows<'a>(
    img: &'a Image,
    what: &'static str,
    pixel_bytes: usize,
) -> Result<impl Iterator<Item = &'a [u8]> + 'a, ConvertError> {
    let row_bytes = img.width as usize * pixel_bytes;
    let step = img.step as usize;
    if step < row_bytes {
        return Err(ConvertError::Step {
            what,
            step: img.step,
            row_bytes,
        });
    }
    let expected = step * img.height as usize;
    if img.data.len() < expected {
        return Err(ConvertError::DataLength {
            what,
            expected,
            actual: img.data.len(),
        });
    }
    Ok((0..img.height as usize).map(move |v| &img.data[v * step..v * step + row_bytes]))
}

pub fn intrinsics(info: &CameraInfo) -> Intrinsics {
    Intrinsics {
        fx: info.k[0],
        fy: info.k[4],
        cx: info.k[2],
        cy: info.k[5],
    }
}

pub fn object_geometry(
    header: &RequestHeader,
    prompt_name: &str,
    instance_id: u32,
    g: &Geometry,
) -> ObjectGeometry {
    let (coef, ratio, rmse) = match &g.plane {
        Some(p) => (
            [p.normal.x, p.normal.y, p.normal.z, p.d],
            p.inlier_ratio,
            p.rmse_m,
        ),
        None => ([f64::NAN; 4], f64::NAN, f64::NAN),
    };
    ObjectGeometry {
        prompt_name: prompt_name.to_string(),
        instance_id,
        centroid: Point {
            x: g.centroid.x,
            y: g.centroid.y,
            z: g.centroid.z,
        },
        points: point_cloud(header, g),
        plane: Plane { coef },
        plane_inlier_ratio: ratio,
        plane_rmse: rmse,
    }
}

const POINT_STEP: u32 = 12;

fn point_cloud(header: &RequestHeader, g: &Geometry) -> PointCloud2 {
    let field = |name: &str, offset: u32| PointField {
        name: name.to_string(),
        offset,
        datatype: PointField::FLOAT32,
        count: 1,
    };
    let mut data = Vec::with_capacity(g.points.len() * POINT_STEP as usize);
    for p in &g.points {
        for c in [p.x, p.y, p.z] {
            data.extend_from_slice(&(c as f32).to_le_bytes());
        }
    }
    let width = g.points.len() as u32;
    PointCloud2 {
        header: Header {
            stamp: header.stamp.clone(),
            frame_id: header.frame_id.clone(),
        },
        height: 1,
        width,
        fields: vec![field("x", 0), field("y", 4), field("z", 8)],
        is_bigendian: false,
        point_step: POINT_STEP,
        row_step: POINT_STEP * width,
        data,
        is_dense: true,
    }
}
