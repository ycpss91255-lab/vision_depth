//! Instance.mask -> core `Mask`, and Frame.camera_info -> core `Intrinsics`
//! (vision_interfaces v0.1.0: Instance.md, Frame.md).
//!
//! Interface under test (`mask_geometry_ros::convert`):
//!   - `mask(&Image) -> Result<Mask, ConvertError>`: `mono8`; any non-zero
//!     value = object pixel, 0 = background (dep-lead 2026-12-09; Instance.md
//!     writes 255); rows read with `step`. Any
//!     other encoding, a `step` smaller than a row or short `data`: `Err`
//!     (Display quotes the encoding when that is the problem). Never panics.
//!   - `intrinsics(&CameraInfo) -> Intrinsics`: from K (row-major 3x3,
//!     fx 0 cx / 0 fy cy / 0 0 1): fx = k[0], fy = k[4], cx = k[2],
//!     cy = k[5]. Range checks stay in the core (`InvalidIntrinsics`).

mod common;

use common::{camera_info, mask_mono8};
use mask_geometry_core::Intrinsics;
use mask_geometry_ros::convert::{intrinsics, mask};
use ros_env::sensor_msgs::msg::Image;

#[test]
fn mono8_255_is_object_0_is_background() {
    let on = [true, false, false, true, true, false];
    let m = mask(&mask_mono8(3, 2, &on, 0)).expect("mono8");
    assert_eq!((m.width, m.height), (3, 2));
    assert_eq!(m.data, on.to_vec());
}

#[test]
fn any_non_zero_value_is_in_the_mask() {
    let img = Image {
        height: 1,
        width: 6,
        encoding: "mono8".to_string(),
        is_bigendian: 0,
        step: 6,
        data: vec![0, 1, 127, 128, 254, 255],
        ..Default::default()
    };
    let m = mask(&img).expect("mono8");
    assert_eq!(m.data, vec![false, true, true, true, true, true]);
}

#[test]
fn mask_row_padding_is_skipped() {
    let on = [true, false, true, false, true, false];
    // Padding bytes are 0x7F: they must not show up as pixels.
    let m = mask(&mask_mono8(3, 2, &on, 5)).expect("mono8 with padding");
    assert_eq!(m.data, on.to_vec());
}

#[test]
fn all_zero_mask_is_a_valid_empty_mask() {
    let m = mask(&mask_mono8(2, 2, &[false; 4], 0)).expect("empty mask");
    assert_eq!(m.data, vec![false; 4]);
}

#[test]
fn mask_other_encodings_are_rejected_and_named() {
    for enc in ["mono16", "8UC3", "rgb8", "16UC1", ""] {
        let mut img = mask_mono8(2, 1, &[true, false], 0);
        img.encoding = enc.to_string();
        match mask(&img) {
            Ok(_) => panic!("mask encoding [{enc}] accepted"),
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
fn mask_short_data_or_small_step_is_an_error() {
    let mut img = mask_mono8(3, 2, &[true; 6], 0);
    img.data.truncate(5);
    assert!(mask(&img).is_err(), "short mask data accepted");

    let mut img = mask_mono8(3, 2, &[true; 6], 0);
    img.step = 2;
    assert!(mask(&img).is_err(), "step 2 < width 3 accepted");
}

#[test]
fn intrinsics_come_from_k() {
    let k = intrinsics(&camera_info(615.5, 616.25, 321.75, 239.5));
    assert_eq!(
        k,
        Intrinsics {
            fx: 615.5,
            fy: 616.25,
            cx: 321.75,
            cy: 239.5
        }
    );
}
