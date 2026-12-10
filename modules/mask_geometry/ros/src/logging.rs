use std::collections::HashMap;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use log::{Level, LevelFilter, Log, Metadata, Record, SetLoggerError};
use rclrs::{LogSeverity, Logger, Node, ToLogParams};

pub fn severity(level: Level) -> LogSeverity {
    match level {
        Level::Trace | Level::Debug => LogSeverity::Debug,
        Level::Info => LogSeverity::Info,
        Level::Warn => LogSeverity::Warn,
        Level::Error => LogSeverity::Error,
    }
}

pub const THROTTLE_PERIOD: Duration = Duration::from_secs(1);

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

pub fn install(node: &Node) -> Result<(), SetLoggerError> {
    log::set_boxed_logger(Box::new(RosLog {
        logger: node.logger().clone(),
        throttle: Mutex::new(Throttle::new(THROTTLE_PERIOD)),
    }))?;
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
