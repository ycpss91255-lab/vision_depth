//! Node `mask_geometry`: pairs `~/input/frame` (vision_interfaces/Frame)
//! with `~/input/segmentation` (vision_interfaces/SegmentationResult) by
//! request_id, computes each object's geometry with mask_geometry_core and
//! publishes `~/output/geometry` (vision_interfaces/ObjectGeometryArray).
//! Topic names, QoS and every core parameter are mandatory parameters:
//! their values come from config/mask_geometry.param.yaml (or a later
//! layer), never from code.
//!
//! Scheduler integration (pipeline_scheduler_msgs StepCommand / StepStatus
//! and the wiring announcement) is not wired yet: the hook points are
//! marked "scheduler hook" below.

use std::process::ExitCode;
use std::sync::{Arc, Mutex};

use mask_geometry_core::Params;
use mask_geometry_ros::pairing::Pairer;
use mask_geometry_ros::params::{cli_param_args, core_params, ParamValues};
use mask_geometry_ros::rclrs::*;
use mask_geometry_ros::request::{process_request, skipped_detail};
use mask_geometry_ros::{logging, qos, ready, shutdown, topics};
use ros_env::vision_interfaces::msg::{Frame, ObjectGeometryArray, SegmentationResult};

const NODE_NAME: &str = "mask_geometry";
const MAX_PENDING_PARAM: &str = "pairing.max_pending";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{NODE_NAME}: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Declares the mandatory parameter `name`; the error names it. The handle
/// is returned so it stays declared while the node runs.
fn mandatory<T: ParameterVariant + 'static>(
    node: &Node,
    name: &str,
) -> Result<MandatoryParameter<T>, String> {
    node.declare_parameter::<T>(name)
        .mandatory()
        .map_err(|e| format!("parameter '{name}': {e}"))
}

/// The core parameters, plus their handles (kept declared while running).
struct CoreParams {
    params: Params,
    _f64: [MandatoryParameter<f64>; 4],
    _bool: MandatoryParameter<bool>,
    _i64: [MandatoryParameter<i64>; 3],
    _str: MandatoryParameter<Arc<str>>,
}

fn declare_core_params(node: &Node) -> Result<CoreParams, String> {
    let min_depth_m = mandatory::<f64>(node, "min_depth_m")?;
    let max_depth_m = mandatory::<f64>(node, "max_depth_m")?;
    let plane_fit_enabled = mandatory::<bool>(node, "plane_fit_enabled")?;
    let min_plane_points = mandatory::<i64>(node, "min_plane_points")?;
    let ransac_distance_threshold_m = mandatory::<f64>(node, "ransac_distance_threshold_m")?;
    let ransac_max_iterations = mandatory::<i64>(node, "ransac_max_iterations")?;
    let ransac_seed = mandatory::<i64>(node, "ransac_seed")?;
    let min_inlier_ratio = mandatory::<f64>(node, "min_inlier_ratio")?;
    let centroid_source = mandatory::<Arc<str>>(node, "centroid_source")?;
    let values = ParamValues {
        min_depth_m: min_depth_m.get(),
        max_depth_m: max_depth_m.get(),
        plane_fit_enabled: plane_fit_enabled.get(),
        min_plane_points: min_plane_points.get(),
        ransac_distance_threshold_m: ransac_distance_threshold_m.get(),
        ransac_max_iterations: ransac_max_iterations.get(),
        ransac_seed: ransac_seed.get(),
        min_inlier_ratio: min_inlier_ratio.get(),
        centroid_source: centroid_source.get().to_string(),
    };
    let params = core_params(&values).map_err(|e| e.to_string())?;
    Ok(CoreParams {
        params,
        _f64: [
            min_depth_m,
            max_depth_m,
            ransac_distance_threshold_m,
            min_inlier_ratio,
        ],
        _bool: plane_fit_enabled,
        _i64: [min_plane_points, ransac_max_iterations, ransac_seed],
        _str: centroid_source,
    })
}

/// `pairing.max_pending` as a queue length (>= 1), plus its handle.
fn declare_max_pending(node: &Node) -> Result<(usize, MandatoryParameter<i64>), String> {
    let param = mandatory::<i64>(node, MAX_PENDING_PARAM)?;
    let value = param.get();
    let max_pending = usize::try_from(value)
        .ok()
        .filter(|n| *n >= 1)
        .ok_or_else(|| {
            format!(
                "parameter '{MAX_PENDING_PARAM}': invalid value {value} (expected an integer >= 1)"
            )
        })?;
    Ok((max_pending, param))
}

/// What both subscriptions share: pair the two halves of a request, then
/// process and publish it.
struct Pipeline {
    pairer: Mutex<Pairer>,
    params: Params,
    publisher: Publisher<ObjectGeometryArray>,
}

impl Pipeline {
    fn on_frame(&self, frame: Frame) {
        let pair = self.pairer().push_frame(frame);
        self.on_pair(pair);
    }

    fn on_segmentation(&self, seg: SegmentationResult) {
        let pair = self.pairer().push_segmentation(seg);
        self.on_pair(pair);
    }

    /// The pairer, also after a callback panicked while holding it.
    fn pairer(&self) -> std::sync::MutexGuard<'_, Pairer> {
        self.pairer.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn on_pair(&self, pair: Option<(Frame, SegmentationResult)>) {
        if let Some((frame, seg)) = pair {
            self.handle(&frame, &seg);
        }
    }

    /// Processes one paired request and publishes its array.
    fn handle(&self, frame: &Frame, seg: &SegmentationResult) {
        let request_id = &seg.header.request_id;
        // scheduler hook: process only when a StepCommand for this request and
        // this node's step (parameter scheduler.step) was received.
        match process_request(frame, seg, &self.params) {
            Ok(out) => {
                let detail = skipped_detail(&out.skipped);
                if !detail.is_empty() {
                    log::warn!("request '{request_id}': {detail}");
                }
                match self.publisher.publish(out.array) {
                    // scheduler hook: StepStatus DONE, detail = `detail`.
                    Ok(()) => {}
                    // scheduler hook: StepStatus FAILED, detail = this text.
                    Err(e) => {
                        log::error!("request '{request_id}': output/geometry: publish failed: {e}")
                    }
                }
            }
            Err(e) => {
                // scheduler hook: StepStatus FAILED, detail = e.to_string().
                log::error!("request '{request_id}': output/geometry: FAILED: {e}");
            }
        }
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // `-p` beats both param files (repo < deployment < -p).
    let node = executor.create_node(NODE_NAME.arguments(cli_param_args(std::env::args())))?;
    // `log` records (core, pairing, this file) go to the node's ROS logger.
    logging::install(&node)?;
    // An old ready file goes now; a new one only once initialisation is done.
    let mut readiness = ready::Readiness::begin(&node)?;

    // Every handle stays alive until spin returns: rclrs undeclares a
    // parameter when its handle is dropped.
    let frame_topic = topics::input(&node, "frame")?;
    let seg_topic = topics::input(&node, "segmentation")?;
    let geometry_topic = topics::output(&node, "geometry")?;
    let frame_qos = qos::input(&node, "frame")?;
    let seg_qos = qos::input(&node, "segmentation")?;
    let geometry_qos = qos::output(&node, "geometry")?;
    let core = declare_core_params(&node)?;
    let (max_pending, _max_pending_param) = declare_max_pending(&node)?;

    let pipeline = Arc::new(Pipeline {
        pairer: Mutex::new(Pairer::new(max_pending)),
        params: core.params.clone(),
        publisher: node.create_publisher::<ObjectGeometryArray>(
            geometry_topic.as_str().qos(geometry_qos.profile()),
        )?,
    });
    let p = Arc::clone(&pipeline);
    let _frame_sub = node.create_subscription(
        frame_topic.as_str().qos(frame_qos.profile()),
        move |msg: Frame| p.on_frame(msg),
    )?;
    let p = Arc::clone(&pipeline);
    let _seg_sub = node.create_subscription(
        seg_topic.as_str().qos(seg_qos.profile()),
        move |msg: SegmentationResult| p.on_segmentation(msg),
    )?;
    // scheduler hook: subscribe StepCommand, publish StepStatus, and apply
    // the wiring announcement (pipeline_scheduler doc/contract.md §1, §4).

    // SIGINT / SIGTERM halt the spin, so the ready file is deleted below.
    shutdown::halt_on_signals(executor.commands().clone())?;
    readiness.ready()?;

    executor.spin(SpinOptions::default()).first_error()?;
    readiness.finish()?;
    Ok(())
}
