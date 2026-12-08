//! Frame and SegmentationResult are paired by header.request_id (issue #1
//! 接點). Messages may arrive in either order.
//!
//! Interface under test (`mask_geometry_ros::pairing`):
//!   `Pairer::new(max_pending: usize)`
//!   `push_frame(&mut self, Frame) -> Option<(Frame, SegmentationResult)>`
//!   `push_segmentation(&mut self, SegmentationResult)
//!       -> Option<(Frame, SegmentationResult)>`
//!   - Returns the pair as soon as both halves of a request_id are in;
//!     the pair then leaves the buffer.
//!   - Each side keeps at most `max_pending` unmatched messages
//!     (parameter pairing.max_pending, >= 1); when full, the oldest is
//!     dropped first and a `log::warn!` names the dropped request_id and
//!     the side (frame / segmentation) (dep-lead 2026-12-09).

mod common;

use common::{frame, segmentation};
use mask_geometry_ros::pairing::Pairer;
use ros_env::vision_interfaces::msg::{Frame, SegmentationResult};

fn ids(pair: Option<(Frame, SegmentationResult)>) -> Option<(String, String)> {
    pair.map(|(f, s)| (f.header.request_id, s.header.request_id))
}

fn both(id: &str) -> Option<(String, String)> {
    Some((id.to_string(), id.to_string()))
}

#[test]
fn frame_first_then_segmentation() {
    let mut p = Pairer::new(4);
    assert_eq!(ids(p.push_frame(frame("r-1"))), None);
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-1", "A", vec![]))),
        both("r-1")
    );
}

#[test]
fn segmentation_first_then_frame() {
    let mut p = Pairer::new(4);
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-1", "A", vec![]))),
        None
    );
    assert_eq!(ids(p.push_frame(frame("r-1"))), both("r-1"));
}

#[test]
fn different_request_ids_do_not_pair() {
    let mut p = Pairer::new(4);
    assert_eq!(ids(p.push_frame(frame("r-1"))), None);
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-2", "A", vec![]))),
        None
    );
    // Both stay pending and pair with their own partner later.
    assert_eq!(ids(p.push_frame(frame("r-2"))), both("r-2"));
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-1", "A", vec![]))),
        both("r-1")
    );
}

#[test]
fn a_pair_leaves_the_buffer() {
    let mut p = Pairer::new(4);
    p.push_frame(frame("r-1"));
    assert!(p
        .push_segmentation(segmentation("r-1", "A", vec![]))
        .is_some());
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-1", "A", vec![]))),
        None,
        "the frame of r-1 was already used"
    );
}

#[test]
fn oldest_pending_frame_is_dropped_when_full() {
    let mut p = Pairer::new(2);
    p.push_frame(frame("r-1"));
    p.push_frame(frame("r-2"));
    p.push_frame(frame("r-3")); // drops r-1
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-1", "A", vec![]))),
        None
    );
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-2", "A", vec![]))),
        both("r-2")
    );
    assert_eq!(
        ids(p.push_segmentation(segmentation("r-3", "A", vec![]))),
        both("r-3")
    );
}

#[test]
fn oldest_pending_segmentation_is_dropped_when_full() {
    let mut p = Pairer::new(1);
    p.push_segmentation(segmentation("r-1", "A", vec![]));
    p.push_segmentation(segmentation("r-2", "A", vec![])); // drops r-1
    assert_eq!(ids(p.push_frame(frame("r-1"))), None);
    assert_eq!(ids(p.push_frame(frame("r-2"))), both("r-2"));
}

// ---- warn log on drop: a test logger collects `log` records ----

use std::sync::{Mutex, OnceLock};

struct Collect(Mutex<Vec<(log::Level, String)>>);

impl log::Log for Collect {
    fn enabled(&self, _: &log::Metadata) -> bool {
        true
    }
    fn log(&self, r: &log::Record) {
        self.0
            .lock()
            .unwrap()
            .push((r.level(), r.args().to_string()));
    }
    fn flush(&self) {}
}

fn records() -> &'static Collect {
    static C: OnceLock<&'static Collect> = OnceLock::new();
    C.get_or_init(|| {
        let c: &'static Collect = Box::leak(Box::new(Collect(Mutex::new(Vec::new()))));
        log::set_logger(c).expect("test logger");
        log::set_max_level(log::LevelFilter::Trace);
        c
    })
}

/// Warn records mentioning `needle` (request ids are unique per test, as
/// tests share the process-wide logger).
fn warns_with(needle: &str) -> Vec<String> {
    records()
        .0
        .lock()
        .unwrap()
        .iter()
        .filter(|(l, m)| *l == log::Level::Warn && m.contains(needle))
        .map(|(_, m)| m.clone())
        .collect()
}

#[test]
fn dropping_a_pending_frame_warns_with_its_request_id() {
    records();
    let mut p = Pairer::new(1);
    p.push_frame(frame("drop-f-1"));
    assert!(
        warns_with("drop-f-1").is_empty(),
        "warned before anything was dropped"
    );
    p.push_frame(frame("drop-f-2")); // drops drop-f-1
    let w = warns_with("drop-f-1");
    assert_eq!(w.len(), 1, "warn records: {w:?}");
    assert!(
        w[0].contains("frame"),
        "warn [{}] does not name the side",
        w[0]
    );
    assert!(warns_with("drop-f-2").is_empty());
}

#[test]
fn dropping_a_pending_segmentation_warns_with_its_request_id() {
    records();
    let mut p = Pairer::new(2);
    p.push_segmentation(segmentation("drop-s-1", "A", vec![]));
    p.push_segmentation(segmentation("drop-s-2", "A", vec![]));
    p.push_segmentation(segmentation("drop-s-3", "A", vec![])); // drops drop-s-1
    let w = warns_with("drop-s-1");
    assert_eq!(w.len(), 1, "warn records: {w:?}");
    assert!(
        w[0].contains("segmentation"),
        "warn [{}] does not name the side",
        w[0]
    );
    assert!(warns_with("drop-s-2").is_empty() && warns_with("drop-s-3").is_empty());
}
