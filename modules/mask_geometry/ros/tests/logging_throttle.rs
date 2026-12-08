//! mask_geometry_ros::logging throttles forwarded `log` records per call site
//! (record file + line): at most one record per site per second, whatever
//! the level (doc/node-spec.md, "log": repeated messages are throttled).
//!
//! The forwarding decision is a plain struct with an injected clock:
//!   `Throttle::new(period)` and
//!   `Throttle::allow(&mut self, file: &str, line: u32, now: Instant) -> bool`
//! (true = forward this record). The level is not part of the key.

use std::time::{Duration, Instant};

use mask_geometry_ros::logging::Throttle;

const SEC: Duration = Duration::from_secs(1);

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

#[test]
fn same_site_only_the_first_record_within_a_second_is_forwarded() {
    let t0 = Instant::now();
    let mut th = Throttle::new(SEC);
    assert!(th.allow("core/src/lib.rs", 10, t0), "first record");
    for n in [0, 1, 200, 500, 999] {
        assert!(
            !th.allow("core/src/lib.rs", 10, t0 + ms(n)),
            "record {n} ms after the first is forwarded"
        );
    }
}

#[test]
fn same_site_forwards_again_after_the_period() {
    let t0 = Instant::now();
    let mut th = Throttle::new(SEC);
    assert!(th.allow("core/src/lib.rs", 10, t0));
    assert!(!th.allow("core/src/lib.rs", 10, t0 + ms(500)));
    assert!(
        th.allow("core/src/lib.rs", 10, t0 + ms(1001)),
        "a record more than a second later is held back"
    );
    // The window restarts at the record that was forwarded.
    assert!(!th.allow("core/src/lib.rs", 10, t0 + ms(1500)));
    assert!(th.allow("core/src/lib.rs", 10, t0 + ms(2002)));
}

#[test]
fn different_sites_are_counted_separately() {
    let t0 = Instant::now();
    let mut th = Throttle::new(SEC);
    assert!(th.allow("core/src/lib.rs", 10, t0));
    assert!(th.allow("core/src/lib.rs", 11, t0), "other line, same file");
    assert!(th.allow("ros/src/main.rs", 10, t0), "same line, other file");
    // Each site keeps its own window.
    assert!(!th.allow("core/src/lib.rs", 10, t0 + ms(100)));
    assert!(!th.allow("core/src/lib.rs", 11, t0 + ms(100)));
    assert!(!th.allow("ros/src/main.rs", 10, t0 + ms(100)));
}

#[test]
fn the_period_is_the_one_given() {
    let t0 = Instant::now();
    let mut th = Throttle::new(ms(100));
    assert!(th.allow("a.rs", 1, t0));
    assert!(!th.allow("a.rs", 1, t0 + ms(50)));
    assert!(th.allow("a.rs", 1, t0 + ms(101)));
}
