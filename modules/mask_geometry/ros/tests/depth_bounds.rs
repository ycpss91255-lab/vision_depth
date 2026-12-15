mod common;

use common::{camera_info, depth_16uc1, depth_32fc1, params, rect_mask, H, W};
use mask_geometry_core::{compute, GeometryError, Params};
use mask_geometry_ros::convert::{depth_image, intrinsics, mask};
use ros_env::sensor_msgs::msg::Image;

fn point_count(image: Image) -> Result<usize, GeometryError> {
    let depth = depth_image(&image).expect("valid depth image");
    let region = mask(&rect_mask(2, 6, 1, 5)).expect("valid mask");
    let camera = intrinsics(&camera_info(500.0, 500.0, 4.0, 3.0));
    let bounds = Params {
        min_depth_m: 0.9,
        max_depth_m: 1.2,
        ..params()
    };
    compute(&region, &depth, &camera, &bounds).map(|geometry| geometry.points.len())
}

fn millimetres(mm: u16) -> Image {
    depth_16uc1(W, H, &[mm; (W * H) as usize], 0)
}

fn metres(m: f32) -> Image {
    depth_32fc1(W, H, &[m; (W * H) as usize], 0)
}

#[test]
fn depth_16uc1_includes_900_mm_at_lower_bound() {
    assert_eq!(point_count(millimetres(900)), Ok(16));
}

#[test]
fn depth_16uc1_includes_1200_mm_at_upper_bound() {
    assert_eq!(point_count(millimetres(1200)), Ok(16));
}

#[test]
fn depth_16uc1_rejects_899_mm_below_lower_bound() {
    assert_eq!(
        point_count(millimetres(899)),
        Err(GeometryError::NoValidDepth { masked_pixels: 16 })
    );
}

#[test]
fn depth_16uc1_rejects_1201_mm_above_upper_bound() {
    assert_eq!(
        point_count(millimetres(1201)),
        Err(GeometryError::NoValidDepth { masked_pixels: 16 })
    );
}

#[test]
fn depth_32fc1_includes_lower_bound() {
    assert_eq!(point_count(metres(0.9)), Ok(16));
}

#[test]
fn depth_32fc1_includes_upper_bound() {
    assert_eq!(point_count(metres(1.2)), Ok(16));
}

#[test]
fn depth_32fc1_rejects_next_value_below_lower_bound() {
    let below = f32::from_bits(0.9_f32.to_bits() - 1);
    assert_eq!(
        point_count(metres(below)),
        Err(GeometryError::NoValidDepth { masked_pixels: 16 })
    );
}

#[test]
fn depth_32fc1_rejects_next_value_above_upper_bound() {
    let above = f32::from_bits(1.2_f32.to_bits() + 1);
    assert_eq!(
        point_count(metres(above)),
        Err(GeometryError::NoValidDepth { masked_pixels: 16 })
    );
}
