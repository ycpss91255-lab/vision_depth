//! Toolchain check: the vision_interfaces v0.1.0 Rust bindings are
//! reachable as `ros_env::vision_interfaces` (image: Dockerfile) and carry
//! the fields this node relies on. Passes as soon as the image is right,
//! so a failure here is a toolchain problem, not missing node code.

use ros_env::geometry_msgs::msg::Point;
use ros_env::shape_msgs::msg::Plane;
use ros_env::vision_interfaces::msg::{
    Frame, Instance, ObjectGeometry, ObjectGeometryArray, RequestHeader, SegmentationResult,
};

#[test]
fn v0_1_0_fields_used_by_mask_geometry() {
    let f = Frame::default();
    let _ = (&f.header.request_id, &f.depth.encoding, f.camera_info.k);
    let s = SegmentationResult {
        header: RequestHeader::default(),
        prompt_name: "A".into(),
        instances: vec![Instance::default()],
    };
    let _ = (&s.instances[0].mask.encoding, s.instances[0].instance_id);
    let a = ObjectGeometryArray {
        header: s.header.clone(),
        geometries: vec![ObjectGeometry {
            prompt_name: s.prompt_name.clone(),
            instance_id: 0,
            centroid: Point::default(),
            points: Default::default(),
            plane: Plane {
                coef: [f64::NAN; 4],
            },
            plane_inlier_ratio: f64::NAN,
            plane_rmse: f64::NAN,
        }],
    };
    assert_eq!(a.geometries.len(), 1);
}
