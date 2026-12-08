//! One request: Frame + SegmentationResult -> ObjectGeometryArray plus the
//! list of skipped objects (dep-lead / coordinator correction 2026-12-09:
//! partial failure is not all-or-nothing).
//!
//! Interface under test (`mask_geometry_ros::request`):
//!   `process_request(&Frame, &SegmentationResult, &Params)
//!       -> Result<RequestOutput, RequestFailure>`
//!   - `RequestOutput { array: ObjectGeometryArray, skipped: Vec<Skipped> }`
//!   - `Skipped { prompt_name: String, instance_id: u32, reason: String }`;
//!     `reason` is the core error's Display text; derives Debug, Clone,
//!     PartialEq.
//!   - array.header = the SegmentationResult's header; one geometry per
//!     object that has a result, in instance order, prompt_name from the
//!     SegmentationResult.
//!   - An object is skipped (listed in `skipped`, not in the array; the
//!     others are output as usual) when its mask holds no valid depth
//!     (core NoValidDepth), its mask encoding is not mono8 (reason quotes
//!     the encoding), or its mask size differs from the depth image (reason
//!     gives both sizes) (dep-lead 2026-12-09).
//!   - `Err(RequestFailure)` (no message; the step reports FAILED with the
//!     failure's Display text as StepStatus.detail):
//!       * no instance at all;
//!       * every object skipped (the text lists each one, as
//!         `<prompt_name>/<instance_id>`);
//!       * Frame and SegmentationResult request_id differ (text quotes both);
//!       * frame-level input errors: unsupported depth encoding (quoted),
//!         invalid intrinsics (text names the field, e.g. fx).
//!
//! `skipped_detail(&[Skipped]) -> String`: the StepStatus.detail text for
//! a DONE step with skipped objects:
//!
//! ```text
//! ""                                                (none skipped)
//! "skipped 1 object: A/0: <reason>"
//! "skipped 2 objects: A/0: <reason>; B/4: <reason>"
//! ```

mod common;

use common::{
    depth_16uc1, frame, frame_with_depth, instance, params, rect_mask, segmentation, H, W,
};
use mask_geometry_ros::request::{process_request, skipped_detail, RequestOutput, Skipped};
use ros_env::vision_interfaces::msg::{Frame, SegmentationResult};

/// Wall at 1.5 m, but row v = 0 has no depth reading (0 mm).
fn frame_top_row_invalid(request_id: &str) -> Frame {
    let mut mm = vec![1500u16; (W * H) as usize];
    for u in 0..W {
        mm[u as usize] = 0;
    }
    frame_with_depth(request_id, depth_16uc1(W, H, &mm, 0))
}

fn ok(frame: &Frame, seg: &SegmentationResult) -> RequestOutput {
    match process_request(frame, seg, &params()) {
        Ok(out) => out,
        Err(e) => panic!("expected Ok, got FAILED: {e}"),
    }
}

fn failed(frame: &Frame, seg: &SegmentationResult) -> String {
    match process_request(frame, seg, &params()) {
        Ok(out) => panic!(
            "expected FAILED, got {} geometries, {} skipped",
            out.array.geometries.len(),
            out.skipped.len()
        ),
        Err(e) => e.to_string(),
    }
}

#[test]
fn every_object_ok_gives_one_geometry_each_in_order() {
    let seg = segmentation(
        "r-1",
        "A",
        vec![
            instance(5, rect_mask(0, 4, 0, 3)),
            instance(2, rect_mask(4, 8, 2, 6)),
        ],
    );
    let out = ok(&frame("r-1"), &seg);
    assert!(out.skipped.is_empty(), "nothing should be skipped");
    let ids: Vec<(String, u32)> = out
        .array
        .geometries
        .iter()
        .map(|g| (g.prompt_name.clone(), g.instance_id))
        .collect();
    assert_eq!(ids, vec![("A".to_string(), 5), ("A".to_string(), 2)]);
}

#[test]
fn array_header_is_the_segmentation_header() {
    let seg = segmentation("r-1", "A", vec![instance(0, rect_mask(2, 6, 1, 5))]);
    let out = ok(&frame("r-1"), &seg);
    let h = &out.array.header;
    assert_eq!(h.request_id, seg.header.request_id);
    assert_eq!(h.frame_id, seg.header.frame_id);
    assert_eq!(h.stamp.sec, seg.header.stamp.sec);
    assert_eq!(h.stamp.nanosec, seg.header.stamp.nanosec);
}

#[test]
fn flat_wall_geometry_end_to_end() {
    // 4 x 4 = 16 pixels on a wall at 1.5 m (16UC1 1500 mm).
    let seg = segmentation("r-1", "A", vec![instance(0, rect_mask(2, 6, 1, 5))]);
    let out = ok(&frame("r-1"), &seg);
    let g = &out.array.geometries[0];
    assert_eq!(g.points.width, 16);
    assert!(
        (g.centroid.z - 1.5).abs() < 1e-9,
        "centroid z {}",
        g.centroid.z
    );
    let c = g.plane.coef;
    assert!(
        c[0].abs() < 1e-6 && c[1].abs() < 1e-6 && (c[2] + 1.0).abs() < 1e-6,
        "normal {c:?} should be (0, 0, -1)"
    );
    assert!((c[3] - 1.5).abs() < 1e-6, "d {} should be 1.5", c[3]);
    assert!((g.plane_inlier_ratio - 1.0).abs() < 1e-12);
}

#[test]
fn object_without_valid_depth_is_skipped_others_are_output() {
    let seg = segmentation(
        "r-1",
        "A",
        vec![
            instance(0, rect_mask(0, 8, 0, 1)), // only row 0: no depth
            instance(4, rect_mask(2, 6, 2, 6)),
        ],
    );
    let out = ok(&frame_top_row_invalid("r-1"), &seg);
    assert_eq!(out.array.geometries.len(), 1);
    assert_eq!(out.array.geometries[0].instance_id, 4);
    assert_eq!(
        out.skipped,
        vec![Skipped {
            prompt_name: "A".to_string(),
            instance_id: 0,
            reason: "no valid depth point in mask (8 masked pixels)".to_string(),
        }]
    );
}

#[test]
fn empty_mask_is_skipped_too() {
    let seg = segmentation(
        "r-1",
        "A",
        vec![
            instance(1, rect_mask(0, 0, 0, 0)),
            instance(2, rect_mask(2, 6, 2, 6)),
        ],
    );
    let out = ok(&frame("r-1"), &seg);
    assert_eq!(out.array.geometries.len(), 1);
    assert_eq!(out.skipped.len(), 1);
    assert_eq!(out.skipped[0].instance_id, 1);
}

#[test]
fn no_instance_is_failed() {
    let msg = failed(&frame("r-1"), &segmentation("r-1", "A", vec![]));
    assert!(msg.contains("no instance"), "detail [{msg}]");
}

#[test]
fn every_object_skipped_is_failed_and_lists_them() {
    let seg = segmentation(
        "r-1",
        "B",
        vec![
            instance(0, rect_mask(0, 8, 0, 1)),
            instance(9, rect_mask(1, 3, 0, 1)),
        ],
    );
    let msg = failed(&frame_top_row_invalid("r-1"), &seg);
    assert!(msg.contains("B/0"), "detail [{msg}] does not list B/0");
    assert!(msg.contains("B/9"), "detail [{msg}] does not list B/9");
}

#[test]
fn request_id_mismatch_is_failed() {
    let seg = segmentation("r-2", "A", vec![instance(0, rect_mask(2, 6, 2, 6))]);
    let msg = failed(&frame("r-1"), &seg);
    assert!(msg.contains("r-1") && msg.contains("r-2"), "detail [{msg}]");
}

#[test]
fn unsupported_depth_encoding_is_failed() {
    let mut f = frame("r-1");
    f.depth.encoding = "mono16".to_string();
    let seg = segmentation("r-1", "A", vec![instance(0, rect_mask(2, 6, 2, 6))]);
    let msg = failed(&f, &seg);
    assert!(msg.contains("mono16"), "detail [{msg}]");
}

#[test]
fn invalid_intrinsics_is_failed() {
    let mut f = frame("r-1");
    f.camera_info.k = [0.0; 9];
    let seg = segmentation("r-1", "A", vec![instance(0, rect_mask(2, 6, 2, 6))]);
    let msg = failed(&f, &seg);
    assert!(msg.contains("fx"), "detail [{msg}]");
}

fn skipped(prompt: &str, id: u32, reason: &str) -> Skipped {
    Skipped {
        prompt_name: prompt.to_string(),
        instance_id: id,
        reason: reason.to_string(),
    }
}

#[test]
fn detail_nothing_skipped_is_empty() {
    assert_eq!(skipped_detail(&[]), "");
}

#[test]
fn detail_one_skipped() {
    assert_eq!(
        skipped_detail(&[skipped(
            "A",
            0,
            "no valid depth point in mask (8 masked pixels)"
        )]),
        "skipped 1 object: A/0: no valid depth point in mask (8 masked pixels)"
    );
}

#[test]
fn detail_several_skipped_in_order() {
    assert_eq!(
        skipped_detail(&[
            skipped("A", 0, "no valid depth point in mask (8 masked pixels)"),
            skipped("B", 4, "no valid depth point in mask (0 masked pixels)"),
        ]),
        "skipped 2 objects: A/0: no valid depth point in mask (8 masked pixels); \
         B/4: no valid depth point in mask (0 masked pixels)"
    );
}

#[test]
fn mask_with_wrong_encoding_is_skipped_with_reason() {
    let mut bad = rect_mask(2, 6, 2, 6);
    bad.encoding = "mono16".to_string();
    let seg = segmentation(
        "r-1",
        "A",
        vec![instance(3, bad), instance(4, rect_mask(2, 6, 2, 6))],
    );
    let out = ok(&frame("r-1"), &seg);
    let ids: Vec<u32> = out.array.geometries.iter().map(|g| g.instance_id).collect();
    assert_eq!(ids, vec![4]);
    assert_eq!(out.skipped.len(), 1);
    assert_eq!(
        (
            out.skipped[0].prompt_name.as_str(),
            out.skipped[0].instance_id
        ),
        ("A", 3)
    );
    let r = &out.skipped[0].reason;
    assert!(
        r.contains("mono16"),
        "reason [{r}] does not quote the encoding"
    );
}

#[test]
fn mask_with_wrong_size_is_skipped_with_reason() {
    // 4 x 3 mask against the 8 x 6 depth image.
    let small = common::mask_mono8(4, 3, &[true; 12], 0);
    let seg = segmentation(
        "r-1",
        "A",
        vec![instance(1, rect_mask(2, 6, 2, 6)), instance(2, small)],
    );
    let out = ok(&frame("r-1"), &seg);
    let ids: Vec<u32> = out.array.geometries.iter().map(|g| g.instance_id).collect();
    assert_eq!(ids, vec![1]);
    assert_eq!(out.skipped.len(), 1);
    assert_eq!(out.skipped[0].instance_id, 2);
    let r = &out.skipped[0].reason;
    assert!(
        r.contains("4x3") && r.contains("8x6"),
        "reason [{r}] lacks the sizes"
    );
}

#[test]
fn only_bad_masks_is_failed() {
    let mut bad = rect_mask(2, 6, 2, 6);
    bad.encoding = "rgb8".to_string();
    let seg = segmentation("r-1", "C", vec![instance(7, bad)]);
    let msg = failed(&frame("r-1"), &seg);
    assert!(msg.contains("C/7"), "detail [{msg}] does not list C/7");
}
