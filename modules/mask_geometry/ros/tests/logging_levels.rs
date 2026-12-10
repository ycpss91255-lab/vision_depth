use log::Level;
use mask_geometry_ros::logging::severity;
use mask_geometry_ros::rclrs::LogSeverity;

#[test]
fn log_levels_map_to_ros_severities() {
    let table = [
        (Level::Trace, LogSeverity::Debug),
        (Level::Debug, LogSeverity::Debug),
        (Level::Info, LogSeverity::Info),
        (Level::Warn, LogSeverity::Warn),
        (Level::Error, LogSeverity::Error),
    ];
    for (level, want) in table {
        assert_eq!(severity(level), want, "log level {level}");
    }
}
