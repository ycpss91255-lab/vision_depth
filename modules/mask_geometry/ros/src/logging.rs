//! Forwards `log` records to the node's ROS logger, so they reach rosout
//! (doc/node-spec.md, "log"). The core logs through the `log` crate only;
//! install the forwarder once, right after the node is created:
//!
//! ```ignore
//! mask_geometry_ros::logging::install(&node)?;
//! ```
//!
//! Level mapping: trace/debug -> DEBUG, info -> INFO, warn -> WARN,
//! error -> ERROR. Which records are printed is up to the ROS logger's
//! level (`--log-level`), not to `log`'s filter.
//!
//! Every record goes out under the node's logger name, from one call site
//! in this module: the file, line and function of a ROS log entry point
//! here, not at the `log::warn!` that produced it.
//!
//! Repeated records are throttled per call site ([`Throttle`]): from each
//! `file:line` that logs, at most one record per second is forwarded,
//! whatever its level; the others are dropped. rclrs' own throttle cannot
//! do this here, as it keys on the forwarder's single call site.

use std::collections::HashMap;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use log::{Level, LevelFilter, Log, Metadata, Record, SetLoggerError};
use rclrs::{LogSeverity, Logger, Node, ToLogParams};

/// The ROS severity a `log` level is forwarded with.
pub fn severity(level: Level) -> LogSeverity {
    match level {
        Level::Trace | Level::Debug => LogSeverity::Debug,
        Level::Info => LogSeverity::Info,
        Level::Warn => LogSeverity::Warn,
        Level::Error => LogSeverity::Error,
    }
}

/// Forwarding period per call site.
pub const THROTTLE_PERIOD: Duration = Duration::from_secs(1);

/// Per-call-site throttle: [`allow`](Self::allow) passes the first record
/// of a site, then nothing from that site until `period` has passed since
/// the last record it passed. The clock is injected, for tests.
#[derive(Debug)]
pub struct Throttle {
    period: Duration,
    last: HashMap<(String, u32), Instant>,
}

impl Throttle {
    pub fn new(period: Duration) -> Self {
        Self {
            period,
            last: HashMap::new(),
        }
    }

    /// Whether a record from `file:line` at `now` is forwarded; if so, its
    /// time starts the site's next window.
    pub fn allow(&mut self, file: &str, line: u32, now: Instant) -> bool {
        if let Some(last) = self.last.get_mut(&(file.to_owned(), line)) {
            if now.saturating_duration_since(*last) < self.period {
                return false;
            }
            *last = now;
            return true;
        }
        self.last.insert((file.to_owned(), line), now);
        true
    }
}

/// Makes `node`'s ROS logger the process-wide `log` logger. Fails if a
/// `log` logger is already installed, including by an earlier call: call it
/// once per process. With several nodes in one process, the node passed
/// first receives every record.
pub fn install(node: &Node) -> Result<(), SetLoggerError> {
    log::set_boxed_logger(Box::new(RosLog {
        logger: node.logger().clone(),
        throttle: Mutex::new(Throttle::new(THROTTLE_PERIOD)),
    }))?;
    // Pass everything on; the ROS logger applies its own level.
    log::set_max_level(LevelFilter::Trace);
    Ok(())
}

struct RosLog {
    logger: Logger,
    throttle: Mutex<Throttle>,
}

impl Log for RosLog {
    fn enabled(&self, _: &Metadata) -> bool {
        true
    }

    fn log(&self, record: &Record) {
        // A record without a location is keyed by its target.
        let file = record.file().unwrap_or(record.target());
        let line = record.line().unwrap_or(0);
        let allowed = self
            .throttle
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .allow(file, line, Instant::now());
        if !allowed {
            return;
        }
        rclrs::log!(
            self.logger.severity(severity(record.level())),
            "{}",
            record.args()
        );
    }

    fn flush(&self) {}
}
