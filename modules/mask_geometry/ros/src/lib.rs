//! ROS 2 layer of mask_geometry, built on rclrs: wraps mask_geometry_core.
//! Needs a sourced ROS environment with vision_interfaces (ROS_DISTRO,
//! AMENT_PREFIX_PATH) to build.
//!
//! The pure parts (parameter, message and request conversions)
//! need no ROS context: [`params`], [`convert`], [`request`]. Pairing by
//! request_id and the scheduler endpoints come from pipeline_scheduler_step.

pub use mask_geometry_core;
pub use rclrs;

pub mod convert;
pub mod logging;
pub mod params;
pub mod qos;
pub mod ready;
pub mod request;
pub mod shutdown;
pub mod topics;
