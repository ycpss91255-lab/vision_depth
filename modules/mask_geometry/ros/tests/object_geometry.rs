//! Core `Geometry` of one object -> vision_interfaces/ObjectGeometry
//! (v0.1.0 ObjectGeometry.md; decision 2026-12-08 B).
//!
//! Interface under test (`mask_geometry_ros::convert`):
//!   `object_geometry(header: &RequestHeader, prompt_name: &str,
//!                    instance_id: u32, g: &Geometry) -> ObjectGeometry`
//!   - prompt_name, instance_id: copied.
//!   - centroid: geometry_msgs/Point from `g.centroid` (metres).
//!   - points: PointCloud2, one point per `g.points` in the same order:
//!     header.stamp / header.frame_id = the request header's; height 1,
//!     width N; fields x, y, z, FLOAT32, count 1, offsets 0 / 4 / 8;
//!     point_step 12, row_step 12 N; little endian; is_dense true.
//!   - plane: coef = [a, b, c, d] = [normal.x, normal.y, normal.z, d];
//!     plane_inlier_ratio, plane_rmse from the plane.
//!   - `g.plane == None`: all four coef and both plane fields are NaN;
//!     the other fields are filled as usual.

mod common;

use common::{header, FRAME_ID};
use mask_geometry_core::{CentroidSource, Geometry, Plane, PlaneStatus, Point3};
use mask_geometry_ros::convert::object_geometry;
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3 { x, y, z }
}

fn geometry(plane: Option<Plane>) -> Geometry {
    Geometry {
        points: vec![p(0.1, -0.2, 1.5), p(-0.25, 0.5, 1.75), p(0.0, 0.0, 2.0)],
        centroid: p(-0.05, 0.1, 1.75),
        centroid_source: CentroidSource::AllValid,
        plane_status: if plane.is_some() {
            PlaneStatus::Fitted
        } else {
            PlaneStatus::Disabled
        },
        plane,
    }
}

fn fitted() -> Plane {
    Plane {
        normal: p(0.0, 0.6, -0.8),
        d: 1.4,
        inlier_ratio: 0.875,
        rmse_m: 0.0025,
    }
}

/// x, y, z of every point of a FLOAT32 xyz little-endian cloud.
fn read_xyz(c: &PointCloud2) -> Vec<[f32; 3]> {
    let f = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    c.data
        .chunks(c.point_step as usize)
        .map(|pt| [f(&pt[0..4]), f(&pt[4..8]), f(&pt[8..12])])
        .collect()
}

#[test]
fn ids_and_centroid_are_copied() {
    let og = object_geometry(&header("r-1"), "A", 7, &geometry(Some(fitted())));
    assert_eq!(og.prompt_name, "A");
    assert_eq!(og.instance_id, 7);
    assert_eq!(
        (og.centroid.x, og.centroid.y, og.centroid.z),
        (-0.05, 0.1, 1.75)
    );
}

#[test]
fn plane_coefficients_and_quality() {
    let og = object_geometry(&header("r-1"), "A", 7, &geometry(Some(fitted())));
    assert_eq!(og.plane.coef, [0.0, 0.6, -0.8, 1.4]);
    assert_eq!(og.plane_inlier_ratio, 0.875);
    assert_eq!(og.plane_rmse, 0.0025);
}

#[test]
fn no_plane_means_six_nans_and_the_rest_filled() {
    let og = object_geometry(&header("r-1"), "B", 3, &geometry(None));
    for (i, c) in og.plane.coef.iter().enumerate() {
        assert!(c.is_nan(), "coef[{i}] = {c}, want NaN");
    }
    assert!(og.plane_inlier_ratio.is_nan(), "plane_inlier_ratio not NaN");
    assert!(og.plane_rmse.is_nan(), "plane_rmse not NaN");
    assert_eq!(og.prompt_name, "B");
    assert_eq!(og.instance_id, 3);
    assert_eq!(og.centroid.z, 1.75);
    assert_eq!(og.points.width, 3);
}

#[test]
fn point_cloud_layout() {
    let og = object_geometry(&header("r-1"), "A", 7, &geometry(Some(fitted())));
    let c = &og.points;
    assert_eq!(c.height, 1);
    assert_eq!(c.width, 3);
    assert_eq!(c.point_step, 12);
    assert_eq!(c.row_step, 36);
    assert!(!c.is_bigendian);
    assert!(c.is_dense);
    assert_eq!(c.data.len(), 36);
    let fields: Vec<(String, u32, u8, u32)> = c
        .fields
        .iter()
        .map(|f| (f.name.clone(), f.offset, f.datatype, f.count))
        .collect();
    assert_eq!(
        fields,
        vec![
            ("x".to_string(), 0, PointField::FLOAT32, 1),
            ("y".to_string(), 4, PointField::FLOAT32, 1),
            ("z".to_string(), 8, PointField::FLOAT32, 1),
        ]
    );
}

#[test]
fn point_cloud_points_in_order() {
    let g = geometry(Some(fitted()));
    let og = object_geometry(&header("r-1"), "A", 7, &g);
    let got = read_xyz(&og.points);
    assert_eq!(got.len(), g.points.len());
    for (i, (got, want)) in got.iter().zip(&g.points).enumerate() {
        assert_eq!(
            *got,
            [want.x as f32, want.y as f32, want.z as f32],
            "point {i}"
        );
    }
}

#[test]
fn point_cloud_header_is_the_request_frame_and_stamp() {
    let h = header("r-1");
    let og = object_geometry(&h, "A", 7, &geometry(Some(fitted())));
    assert_eq!(og.points.header.frame_id, FRAME_ID);
    assert_eq!(og.points.header.stamp.sec, h.stamp.sec);
    assert_eq!(og.points.header.stamp.nanosec, h.stamp.nanosec);
}
