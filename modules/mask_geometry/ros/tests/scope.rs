mod common;

use common::*;
use mask_geometry_ros::request::{process_request, skipped_detail, RequestFailure};
use ros_env::vision_interfaces::msg::{Frame, Instance};

fn scene() -> Frame {
    let slope = 85.0_f64.to_radians().tan();
    let depths: Vec<f32> = (0..W * H)
        .map(|i| {
            let u = i % W;
            if u < 4 {
                (1.0 / (1.0 + slope * (f64::from(u) - 1.5) / 500.0)) as f32
            } else {
                1.0
            }
        })
        .collect();
    let mut f = frame_with_depth("scope", depth_32fc1(W, H, &depths, 0));
    f.camera_info = camera_info(500.0, 500.0, 1.5, 2.5);
    f
}

fn steep() -> Instance {
    instance(7, rect_mask(0, 4, 1, 5))
}

fn flat() -> Instance {
    instance(8, rect_mask(4, 8, 1, 5))
}

#[test]
fn out_of_scope_object_is_skipped_without_losing_valid_geometry() {
    let seg = segmentation("scope", "panel", vec![steep(), flat()]);
    let out = process_request(&scene(), &seg, &params()).expect("partial DONE");
    assert_eq!(
        skipped_detail(&out.skipped),
        "skipped 1 object: panel/7: tilt_deg 85.0 > max_tilt_deg 80.0"
    );
    assert_eq!(out.array.geometries.len(), 1);
    assert_eq!(out.array.geometries[0].instance_id, 8);
}

#[test]
fn only_out_of_scope_object_fails_the_request() {
    let seg = segmentation("scope", "panel", vec![steep()]);
    let error = process_request(&scene(), &seg, &params()).unwrap_err();
    assert!(matches!(error, RequestFailure::AllSkipped(_)));
    assert_eq!(
        error.to_string(),
        "every object skipped: panel/7: tilt_deg 85.0 > max_tilt_deg 80.0"
    );
}

#[test]
fn in_scope_object_is_done_with_a_plane() {
    let seg = segmentation("scope", "panel", vec![flat()]);
    let out = process_request(&scene(), &seg, &params()).expect("DONE");
    assert!(out.skipped.is_empty());
    assert_eq!(out.array.geometries.len(), 1);
    let g = &out.array.geometries[0];
    assert_eq!(g.instance_id, 8);
    assert_eq!(g.points.width, 16);
    assert!((g.centroid.z - 1.0).abs() < 1e-9);
    assert!((g.plane.coef[2] + 1.0).abs() < 1e-6);
    assert!((g.plane.coef[3] - 1.0).abs() < 1e-6);
}
