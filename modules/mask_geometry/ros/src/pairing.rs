//! Pairs Frame and SegmentationResult by `header.request_id`; the two may
//! arrive in either order.
//!
//! Each side keeps at most `max_pending` unmatched messages (parameter
//! `pairing.max_pending`); when a side is full, its oldest message is
//! dropped with a `log::warn!` naming the side and the request_id.

use std::collections::VecDeque;

use ros_env::vision_interfaces::msg::{Frame, SegmentationResult};

/// The buffers of unmatched messages, oldest first.
#[derive(Debug)]
pub struct Pairer {
    max_pending: usize,
    frames: VecDeque<Frame>,
    segmentations: VecDeque<SegmentationResult>,
}

impl Pairer {
    /// `max_pending` is clamped to at least 1.
    pub fn new(max_pending: usize) -> Self {
        Self {
            max_pending: max_pending.max(1),
            frames: VecDeque::new(),
            segmentations: VecDeque::new(),
        }
    }

    /// The pair, once the segmentation of the same request_id is in.
    pub fn push_frame(&mut self, frame: Frame) -> Option<(Frame, SegmentationResult)> {
        let id = &frame.header.request_id;
        if let Some(i) = self
            .segmentations
            .iter()
            .position(|s| &s.header.request_id == id)
        {
            let seg = self.segmentations.remove(i)?;
            return Some((frame, seg));
        }
        push_bounded(&mut self.frames, frame, self.max_pending, "frame", |f| {
            &f.header.request_id
        });
        None
    }

    /// The pair, once the frame of the same request_id is in.
    pub fn push_segmentation(
        &mut self,
        seg: SegmentationResult,
    ) -> Option<(Frame, SegmentationResult)> {
        let id = &seg.header.request_id;
        if let Some(i) = self.frames.iter().position(|f| &f.header.request_id == id) {
            let frame = self.frames.remove(i)?;
            return Some((frame, seg));
        }
        push_bounded(
            &mut self.segmentations,
            seg,
            self.max_pending,
            "segmentation",
            |s| &s.header.request_id,
        );
        None
    }
}

fn push_bounded<T>(
    queue: &mut VecDeque<T>,
    item: T,
    max: usize,
    side: &str,
    request_id: impl Fn(&T) -> &String,
) {
    while queue.len() >= max {
        if let Some(old) = queue.pop_front() {
            log::warn!(
                "pairing: dropped pending {side} of request_id '{}' (pairing.max_pending {max} reached)",
                request_id(&old)
            );
        }
    }
    queue.push_back(item);
}
