use mask_geometry_ros::request::{required_inputs, RequestFailure};

fn failure(frame: Option<u8>, segmentation: Option<u16>) -> RequestFailure {
    match required_inputs(frame, segmentation) {
        Ok(pair) => panic!("expected FAILED, got {pair:?}"),
        Err(e) => e,
    }
}

#[test]
fn both_inputs_present_are_returned_as_a_pair() {
    assert_eq!(required_inputs(Some(1u8), Some(2u16)), Ok((1u8, 2u16)));
}

#[test]
fn frame_absent_is_failed_naming_frame_as_skipped() {
    let e = failure(None, Some(2));
    assert_eq!(e, RequestFailure::InputsSkipped(vec!["frame".to_string()]));
    let msg = e.to_string();
    assert!(
        msg.contains("frame") && msg.contains("skipped"),
        "detail [{msg}]"
    );
    assert!(!msg.contains("segmentation"), "detail [{msg}]");
}

#[test]
fn segmentation_absent_is_failed_naming_segmentation_as_skipped() {
    let e = failure(Some(1), None);
    assert_eq!(
        e,
        RequestFailure::InputsSkipped(vec!["segmentation".to_string()])
    );
    let msg = e.to_string();
    assert!(
        msg.contains("segmentation") && msg.contains("skipped"),
        "detail [{msg}]"
    );
    assert!(!msg.contains("frame"), "detail [{msg}]");
}

#[test]
fn both_absent_is_failed_naming_both_in_port_order() {
    let e = failure(None, None);
    assert_eq!(
        e,
        RequestFailure::InputsSkipped(vec!["frame".to_string(), "segmentation".to_string()])
    );
    let msg = e.to_string();
    let f = msg.find("frame").expect("frame named");
    let s = msg.find("segmentation").expect("segmentation named");
    assert!(f < s, "detail [{msg}] lists ports out of order");
    assert!(msg.contains("skipped"), "detail [{msg}]");
}
