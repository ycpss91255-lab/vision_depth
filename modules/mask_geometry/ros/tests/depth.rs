//! Frame.depth (sensor_msgs/Image) -> core `DepthImage` in metres
//! (decision 2026-12-08 C/G3; vision_interfaces v0.1.0 Frame.md).
//!
//! Interface under test (`mask_geometry_ros::convert`):
//!   `depth_image(&Image) -> Result<DepthImage, ConvertError>`
//!   - 16UC1: millimetres -> metres (value / 1000); 0 stays 0 (the core
//!     treats 0 as "no reading").
//!   - 32FC1: metres, copied as is (NaN / inf / 0 kept; the core rejects them).
//!   - Rows are read with `step` (row padding ignored); `is_bigendian`
//!     is honoured.
//!   - Any other encoding, a `step` smaller than a row, or `data` shorter
//!     than `step * height`: `Err`, whose Display names the problem
//!     (the encoding for an unsupported one). Never panics.

mod common;

use common::{depth_16uc1, depth_32fc1};
use mask_geometry_ros::convert::depth_image;
use ros_env::sensor_msgs::msg::Image;

#[test]
fn depth_16uc1_millimetres_become_metres() {
    let mm = [0u16, 1, 1000, 1500, 65535, 250];
    let d = depth_image(&depth_16uc1(3, 2, &mm, 0)).expect("16UC1");
    assert_eq!((d.width, d.height), (3, 2));
    let want = [0.0f32, 0.001, 1.0, 1.5, 65.535, 0.25];
    assert_eq!(d.data.len(), want.len());
    for (i, (got, want)) in d.data.iter().zip(want).enumerate() {
        // Relative: f32 near 65 m has a step of about 8e-6.
        assert!(
            (got - want).abs() <= 1e-6 * want.abs().max(1.0),
            "pixel {i}: got {got}, want {want}"
        );
    }
}

#[test]
fn depth_16uc1_zero_stays_zero() {
    let d = depth_image(&depth_16uc1(2, 1, &[0, 0], 0)).expect("16UC1");
    assert_eq!(d.data, vec![0.0, 0.0]);
}

#[test]
fn depth_16uc1_row_padding_is_skipped() {
    let mm = [1000u16, 2000, 3000, 4000, 5000, 6000];
    let d = depth_image(&depth_16uc1(3, 2, &mm, 6)).expect("16UC1 with step padding");
    assert_eq!(d.data, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
}

#[test]
fn depth_16uc1_big_endian() {
    let img = Image {
        height: 1,
        width: 2,
        encoding: "16UC1".to_string(),
        is_bigendian: 1,
        step: 4,
        data: [1500u16.to_be_bytes(), 2u16.to_be_bytes()].concat(),
        ..Default::default()
    };
    let d = depth_image(&img).expect("big-endian 16UC1");
    assert!((d.data[0] - 1.5).abs() < 1e-6, "got {}", d.data[0]);
    assert!((d.data[1] - 0.002).abs() < 1e-6, "got {}", d.data[1]);
}

#[test]
fn depth_32fc1_metres_are_kept_including_invalid_values() {
    let m = [1.25f32, 0.0, f32::NAN, f32::INFINITY];
    let d = depth_image(&depth_32fc1(2, 2, &m, 0)).expect("32FC1");
    assert_eq!((d.width, d.height), (2, 2));
    assert_eq!(d.data[0], 1.25);
    assert_eq!(d.data[1], 0.0);
    assert!(d.data[2].is_nan());
    assert_eq!(d.data[3], f32::INFINITY);
}

#[test]
fn depth_32fc1_row_padding_is_skipped() {
    let m = [1.0f32, 2.0, 3.0, 4.0];
    let d = depth_image(&depth_32fc1(2, 2, &m, 8)).expect("32FC1 with padding");
    assert_eq!(d.data, vec![1.0, 2.0, 3.0, 4.0]);
}

#[test]
fn other_encodings_are_rejected_and_named() {
    for enc in ["mono8", "rgb8", "16SC1", "32FC3", "mono16", "16uc1", ""] {
        let mut img = depth_16uc1(2, 1, &[1000, 1000], 0);
        img.encoding = enc.to_string();
        match depth_image(&img) {
            Ok(_) => panic!("encoding [{enc}] accepted"),
            Err(e) => {
                let msg = e.to_string();
                assert!(
                    msg.contains(&format!("'{enc}'")) || msg.contains(&format!("\"{enc}\"")),
                    "error [{msg}] does not quote the encoding [{enc}]"
                );
            }
        }
    }
}

#[test]
fn short_data_is_an_error_not_a_panic() {
    let mut img = depth_16uc1(3, 2, &[1000; 6], 0);
    img.data.truncate(img.data.len() - 1);
    assert!(depth_image(&img).is_err(), "16UC1 with short data accepted");

    let mut img = depth_32fc1(3, 2, &[1.0; 6], 0);
    img.data.truncate(5);
    assert!(depth_image(&img).is_err(), "32FC1 with short data accepted");
}

#[test]
fn step_smaller_than_a_row_is_an_error() {
    let mut img = depth_16uc1(3, 2, &[1000; 6], 0);
    img.step = 5; // a row needs 6 bytes
    assert!(depth_image(&img).is_err(), "step 5 < 6 accepted");
}
