#![allow(dead_code)]

use mask_geometry_core::{CentroidSource, Params};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::sensor_msgs::msg::{CameraInfo, Image};
use ros_env::vision_interfaces::msg::{Frame, Instance, RequestHeader, SegmentationResult};

pub const W: u32 = 8;
pub const H: u32 = 6;
pub const FRAME_ID: &str = "camera_color_optical_frame";

pub fn header(request_id: &str) -> RequestHeader {
    RequestHeader {
        request_id: request_id.to_string(),
        stamp: Time {
            sec: 1_796_745_600,
            nanosec: 250_000_000,
        },
        frame_id: FRAME_ID.to_string(),
    }
}

pub fn depth_16uc1(width: u32, height: u32, mm: &[u16], pad: u32) -> Image {
    assert_eq!(mm.len(), (width * height) as usize);
    let step = 2 * width + pad;
    let mut data = Vec::new();
    for row in mm.chunks(width as usize) {
        for v in row {
            data.extend_from_slice(&v.to_le_bytes());
        }
        data.extend(std::iter::repeat(0xAB).take(pad as usize));
    }
    Image {
        height,
        width,
        encoding: "16UC1".to_string(),
        is_bigendian: 0,
        step,
        data,
        ..Default::default()
    }
}

pub fn depth_32fc1(width: u32, height: u32, m: &[f32], pad: u32) -> Image {
    assert_eq!(m.len(), (width * height) as usize);
    let step = 4 * width + pad;
    let mut data = Vec::new();
    for row in m.chunks(width as usize) {
        for v in row {
            data.extend_from_slice(&v.to_le_bytes());
        }
        data.extend(std::iter::repeat(0xAB).take(pad as usize));
    }
    Image {
        height,
        width,
        encoding: "32FC1".to_string(),
        is_bigendian: 0,
        step,
        data,
        ..Default::default()
    }
}

pub fn mask_mono8(width: u32, height: u32, on: &[bool], pad: u32) -> Image {
    assert_eq!(on.len(), (width * height) as usize);
    let step = width + pad;
    let mut data = Vec::new();
    for row in on.chunks(width as usize) {
        data.extend(row.iter().map(|&b| if b { 255u8 } else { 0u8 }));
        data.extend(std::iter::repeat(0x7F).take(pad as usize));
    }
    Image {
        height,
        width,
        encoding: "mono8".to_string(),
        is_bigendian: 0,
        step,
        data,
        ..Default::default()
    }
}

pub fn rect_mask(u0: u32, u1: u32, v0: u32, v1: u32) -> Image {
    let mut on = vec![false; (W * H) as usize];
    for v in v0..v1 {
        for u in u0..u1 {
            on[(v * W + u) as usize] = true;
        }
    }
    mask_mono8(W, H, &on, 0)
}

pub fn camera_info(fx: f64, fy: f64, cx: f64, cy: f64) -> CameraInfo {
    CameraInfo {
        height: H,
        width: W,
        k: [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        ..Default::default()
    }
}

pub fn frame(request_id: &str) -> Frame {
    frame_with_depth(
        request_id,
        depth_16uc1(W, H, &vec![1500; (W * H) as usize], 0),
    )
}

pub fn frame_with_depth(request_id: &str, depth: Image) -> Frame {
    Frame {
        header: header(request_id),
        color: Image {
            height: H,
            width: W,
            encoding: "rgb8".to_string(),
            step: 3 * W,
            data: vec![0; (3 * W * H) as usize],
            ..Default::default()
        },
        depth,
        camera_info: camera_info(500.0, 500.0, 4.0, 3.0),
    }
}

pub fn instance(instance_id: u32, mask: Image) -> Instance {
    Instance {
        instance_id,
        mask,
        confidence: 0.9,
        ..Default::default()
    }
}

pub fn segmentation(
    request_id: &str,
    prompt_name: &str,
    instances: Vec<Instance>,
) -> SegmentationResult {
    SegmentationResult {
        header: header(request_id),
        prompt_name: prompt_name.to_string(),
        instances,
    }
}

pub fn params() -> Params {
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
        min_plane_points: 10,
        ransac_distance_threshold_m: 0.01,
        ransac_distance_sigma_multiplier: 3.0,
        ransac_max_distance_m: 0.015,
        ransac_max_iterations: 200,
        ransac_seed: 42,
        min_inlier_ratio: 0.5,
        centroid_source: CentroidSource::AllValid,
    }
}

pub fn module_dir() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("ros/ has a parent")
        .to_path_buf()
}
