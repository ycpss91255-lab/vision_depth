//! Node `mask_geometry`, a step of the pipeline scheduler
//! (pipeline_scheduler_step::ros::StepNode): `~/input/frame`
//! (vision_interfaces/Frame) and `~/input/segmentation`
//! (vision_interfaces/SegmentationResult) are paired by request_id; on a
//! ONCE StepCommand for its step (parameter scheduler.step) the node
//! computes each object's geometry with mask_geometry_core, publishes
//! `~/output/geometry` (vision_interfaces/ObjectGeometryArray) and reports
//! DONE (detail: the skipped objects, if any) or FAILED (no data
//! published). Data without a command is not processed.
//! Topic names, QoS, the core and the scheduler.* parameters are mandatory
//! parameters: their values come from config/mask_geometry.param.yaml (or a
//! later layer), never from code.

use std::process::ExitCode;
use std::sync::Arc;

use mask_geometry_core::Params;
use mask_geometry_ros::params::{cli_param_args, core_params, ParamValues};
use mask_geometry_ros::rclrs::*;
use mask_geometry_ros::request::{process_request, skipped_detail};
use mask_geometry_ros::{logging, qos, ready, shutdown, topics};
use pipeline_scheduler_step::ros::{OutputPort, StepNode, StepRequest};
use ros_env::vision_interfaces::msg::{Frame, ObjectGeometryArray, SegmentationResult};

const NODE_NAME: &str = "mask_geometry";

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

/// Port names (module.toml; also the `<port>` of topics.* and qos.*).
const FRAME: &str = "frame";
const SEGMENTATION: &str = "segmentation";
const GEOMETRY: &str = "geometry";

/// One ONCE request: its paired inputs -> the array on output/geometry,
/// then DONE (with the skipped objects as detail) or FAILED.
fn handle(req: StepRequest, params: &Params, output: &OutputPort<ObjectGeometryArray>) {
    match process(&req, params, output) {
        Ok(detail) => req.done_with(&detail),
        Err(reason) => req.failed(&reason),
    }
}

/// Processes and publishes one request: `Ok(DONE detail)` or
/// `Err(FAILED reason)`, each logged here with the request_id.
fn process(
    req: &StepRequest,
    params: &Params,
    output: &OutputPort<ObjectGeometryArray>,
) -> Result<String, String> {
    let request_id = req.request_id();
    let (Some(frame), Some(seg)) = (
        req.input::<Frame>(FRAME),
        req.input::<SegmentationResult>(SEGMENTATION),
    ) else {
        let reason = "paired inputs frame / segmentation missing";
        log::error!("request '{request_id}': output/geometry: FAILED: {reason}");
        return Err(reason.to_string());
    };
    let out = process_request(&frame, &seg, params).map_err(|e| {
        let reason = e.to_string();
        log::error!("request '{request_id}': output/geometry: FAILED: {reason}");
        reason
    })?;
    let detail = skipped_detail(&out.skipped);
    if !detail.is_empty() {
        log::warn!("request '{request_id}': {detail}");
    }
    output.publish(out.array).map_err(|e| {
        let reason = format!("output/geometry: publish failed: {e}");
        log::error!("request '{request_id}': {reason}");
        reason
    })?;
    Ok(detail)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // `-p` beats both param files (repo < deployment < -p).
    let node = executor.create_node(NODE_NAME.arguments(cli_param_args(std::env::args())))?;
    // `log` records (core, this file) go to the node's ROS logger.
    logging::install(&node)?;
    // An old ready file goes now; a new one only once initialisation is done.
    let mut readiness = ready::Readiness::begin(&node)?;

    // Every handle stays alive until spin returns: rclrs undeclares a
    // parameter when its handle is dropped.
    let frame_topic = topics::input(&node, FRAME)?;
    let seg_topic = topics::input(&node, SEGMENTATION)?;
    let geometry_topic = topics::output(&node, GEOMETRY)?;
    let frame_qos = qos::input(&node, FRAME)?;
    let seg_qos = qos::input(&node, SEGMENTATION)?;
    let geometry_qos = qos::output(&node, GEOMETRY)?;
    let core = declare_core_params(&node)?;
    // scheduler.* parameters; StepCommand / StepStatus / Wiring endpoints.
    let step = StepNode::new(&node)?;

    let output = step.output::<ObjectGeometryArray>(
        GEOMETRY,
        geometry_topic.as_str(),
        geometry_qos.profile(),
    )?;
    // Paired by request_id and kept by the package (scheduler.input_buffer)
    // until a ONCE for that request_id comes; no per-message callback.
    step.paired_input::<Frame, _, _>(
        FRAME,
        frame_topic.as_str(),
        frame_qos.profile(),
        |m: &Frame| m.header.request_id.clone(),
        |_| {},
    )?;
    step.paired_input::<SegmentationResult, _, _>(
        SEGMENTATION,
        seg_topic.as_str(),
        seg_qos.profile(),
        |m: &SegmentationResult| m.header.request_id.clone(),
        |_| {},
    )?;
    let params = core.params.clone();
    step.on_command(move |req: StepRequest| handle(req, &params, &output));

    // SIGINT / SIGTERM halt the spin, so the ready file is deleted below.
    shutdown::halt_on_signals(executor.commands().clone())?;
    readiness.ready()?;

    executor.spin(SpinOptions::default()).first_error()?;
    readiness.finish()?;
    Ok(())
}
