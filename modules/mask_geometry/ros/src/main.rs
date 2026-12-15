use std::process::ExitCode;
use std::sync::Arc;

use mask_geometry_core::Params;
use mask_geometry_ros::params::{cli_param_args, core_params, ParamValues};
use mask_geometry_ros::rclrs::*;
use mask_geometry_ros::request::{
    process_request, required_inputs, skipped_detail, RequestFailure,
};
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

fn mandatory<T: ParameterVariant + 'static>(
    node: &Node,
    name: &str,
) -> Result<MandatoryParameter<T>, String> {
    node.declare_parameter::<T>(name)
        .mandatory()
        .map_err(|e| format!("parameter '{name}': {e}"))
}

struct CoreParams {
    params: Params,
    _f64: [MandatoryParameter<f64>; 12],
    _bool: MandatoryParameter<bool>,
    _i64: [MandatoryParameter<i64>; 4],
    _str: MandatoryParameter<Arc<str>>,
}

fn declare_core_params(node: &Node) -> Result<CoreParams, String> {
    let min_depth_m = mandatory::<f64>(node, "min_depth_m")?;
    let max_depth_m = mandatory::<f64>(node, "max_depth_m")?;
    let plane_fit_enabled = mandatory::<bool>(node, "plane_fit_enabled")?;
    let min_valid_points = mandatory::<i64>(node, "min_valid_points")?;
    let min_centroid_z_m = mandatory::<f64>(node, "min_centroid_z_m")?;
    let max_centroid_z_m = mandatory::<f64>(node, "max_centroid_z_m")?;
    let max_tilt_deg = mandatory::<f64>(node, "max_tilt_deg")?;
    let max_plane_rmse_m = mandatory::<f64>(node, "max_plane_rmse_m")?;
    let min_mask_span_m = mandatory::<f64>(node, "min_mask_span_m")?;
    let min_mask_span_sigma = mandatory::<f64>(node, "min_mask_span_sigma")?;
    let min_plane_points = mandatory::<i64>(node, "min_plane_points")?;
    let ransac_distance_threshold_m = mandatory::<f64>(node, "ransac_distance_threshold_m")?;
    let ransac_distance_sigma_multiplier =
        mandatory::<f64>(node, "ransac_distance_sigma_multiplier")?;
    let ransac_max_distance_m = mandatory::<f64>(node, "ransac_max_distance_m")?;
    let ransac_max_iterations = mandatory::<i64>(node, "ransac_max_iterations")?;
    let ransac_seed = mandatory::<i64>(node, "ransac_seed")?;
    let min_inlier_ratio = mandatory::<f64>(node, "min_inlier_ratio")?;
    let centroid_source = mandatory::<Arc<str>>(node, "centroid_source")?;
    let values = ParamValues {
        min_depth_m: min_depth_m.get(),
        max_depth_m: max_depth_m.get(),
        plane_fit_enabled: plane_fit_enabled.get(),
        min_valid_points: min_valid_points.get(),
        min_centroid_z_m: min_centroid_z_m.get(),
        max_centroid_z_m: max_centroid_z_m.get(),
        max_tilt_deg: max_tilt_deg.get(),
        max_plane_rmse_m: max_plane_rmse_m.get(),
        min_mask_span_m: min_mask_span_m.get(),
        min_mask_span_sigma: min_mask_span_sigma.get(),
        min_plane_points: min_plane_points.get(),
        ransac_distance_threshold_m: ransac_distance_threshold_m.get(),
        ransac_distance_sigma_multiplier: ransac_distance_sigma_multiplier.get(),
        ransac_max_distance_m: ransac_max_distance_m.get(),
        ransac_max_iterations: ransac_max_iterations.get(),
        ransac_seed: ransac_seed.get(),
        min_inlier_ratio: min_inlier_ratio.get(),
        centroid_source: centroid_source.get().to_string(),
    };
    let params = core_params(&values).map_err(|e| e.to_string())?;
    Ok(CoreParams {
        params,
        _f64: [
            min_centroid_z_m,
            max_centroid_z_m,
            max_tilt_deg,
            max_plane_rmse_m,
            min_mask_span_m,
            min_mask_span_sigma,
            min_depth_m,
            max_depth_m,
            ransac_distance_threshold_m,
            ransac_distance_sigma_multiplier,
            ransac_max_distance_m,
            min_inlier_ratio,
        ],
        _bool: plane_fit_enabled,
        _i64: [
            min_valid_points,
            min_plane_points,
            ransac_max_iterations,
            ransac_seed,
        ],
        _str: centroid_source,
    })
}

const FRAME: &str = "frame";
const SEGMENTATION: &str = "segmentation";
const GEOMETRY: &str = "geometry";

fn handle(req: StepRequest, params: &Params, output: &OutputPort<ObjectGeometryArray>) {
    match process(&req, params, output) {
        Ok(detail) => req.done_with(&detail),
        Err(reason) => req.failed(&reason),
    }
}

fn process(
    req: &StepRequest,
    params: &Params,
    output: &OutputPort<ObjectGeometryArray>,
) -> Result<String, String> {
    let request_id = req.request_id();
    let fail = |e: RequestFailure| {
        let reason = e.to_string();
        log::error!("request '{request_id}': output/geometry: FAILED: {reason}");
        reason
    };
    let (frame, seg) = required_inputs(
        req.input::<Frame>(FRAME),
        req.input::<SegmentationResult>(SEGMENTATION),
    )
    .map_err(fail)?;
    let out = process_request(&frame, &seg, params).map_err(fail)?;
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
    let node = executor.create_node(NODE_NAME.arguments(cli_param_args(std::env::args())))?;
    logging::install(&node)?;
    let mut readiness = ready::Readiness::begin(&node)?;

    let frame_topic = topics::input(&node, FRAME)?;
    let seg_topic = topics::input(&node, SEGMENTATION)?;
    let geometry_topic = topics::output(&node, GEOMETRY)?;
    let frame_qos = qos::input(&node, FRAME)?;
    let seg_qos = qos::input(&node, SEGMENTATION)?;
    let geometry_qos = qos::output(&node, GEOMETRY)?;
    let core = declare_core_params(&node)?;
    let step = StepNode::new(&node)?;

    let output = step.output::<ObjectGeometryArray>(
        GEOMETRY,
        geometry_topic.as_str(),
        geometry_qos.profile(),
    )?;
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

    shutdown::halt_on_signals(executor.commands().clone())?;
    readiness.ready()?;

    executor.spin(SpinOptions::default()).first_error()?;
    readiness.finish()?;
    Ok(())
}
