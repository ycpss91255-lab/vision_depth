//! Parameters of mask_geometry.
//!
//! [`core_params`] turns the merged parameter values into the core's
//! [`Params`]; their defaults live only in config/mask_geometry.param.yaml.
//!
//! Parameter layers (doc/node-spec.md, "參數分層"): repo param file <
//! deployment param file < `-p` at start.
//!
//! rcl alone does not give that order: with two `--params-file`, a value in
//! the later file beats a `-p` given on the command line. So this module takes
//! the `-p` rules of the command line and hands them to the node again as
//! node-specific arguments (rclrs `NodeOptions::arguments`), which rank above
//! every global argument, param files included. The rules are passed on
//! verbatim: rcl parses them as it parses the original, so value types
//! keep their usual meaning. A node-name prefix (`-p <node>:<name>:=<value>`)
//! is passed on too, but rclrs 0.8 only applies `-p` rules stored under
//! `/**` or the node's fully qualified name, and rcl does not accept a `/`
//! in that prefix: a prefixed rule has no effect on the node either way.
//!
//! ```ignore
//! let node = executor.create_node(
//!     "my_node".arguments(mask_geometry_ros::params::cli_param_args(std::env::args())),
//! )?;
//! ```

use std::fmt;

use mask_geometry_core::{CentroidSource, GeometryError, Params};

/// The merged values of the core parameters, as ROS reads them (one field
/// per parameter of config/mask_geometry.param.yaml).
#[derive(Debug, Clone, PartialEq)]
pub struct ParamValues {
    pub min_depth_m: f64,
    pub max_depth_m: f64,
    pub plane_fit_enabled: bool,
    pub min_plane_points: i64,
    pub ransac_distance_threshold_m: f64,
    pub ransac_max_iterations: i64,
    pub ransac_seed: i64,
    pub min_inlier_ratio: f64,
    pub centroid_source: String,
}

/// A parameter value the node cannot use; `Display` names the parameter.
#[derive(Debug, Clone, PartialEq)]
pub struct ParamError(String);

impl fmt::Display for ParamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ParamError {}

/// `v` as the core [`Params`], checked with [`Params::validate`].
pub fn core_params(v: &ParamValues) -> Result<Params, ParamError> {
    let p = Params {
        min_depth_m: v.min_depth_m,
        max_depth_m: v.max_depth_m,
        plane_fit_enabled: v.plane_fit_enabled,
        min_plane_points: non_negative("min_plane_points", v.min_plane_points)?,
        ransac_distance_threshold_m: v.ransac_distance_threshold_m,
        ransac_max_iterations: non_negative("ransac_max_iterations", v.ransac_max_iterations)?,
        ransac_seed: non_negative("ransac_seed", v.ransac_seed)?,
        min_inlier_ratio: v.min_inlier_ratio,
        centroid_source: centroid_source(&v.centroid_source)?,
    };
    // The core's message names the offending parameter.
    p.validate().map_err(|e| match e {
        GeometryError::InvalidParams(msg) => ParamError(format!("parameter {msg}")),
        other => ParamError(other.to_string()),
    })?;
    Ok(p)
}

fn centroid_source(s: &str) -> Result<CentroidSource, ParamError> {
    match s {
        "all_valid" => Ok(CentroidSource::AllValid),
        "plane_inliers" => Ok(CentroidSource::PlaneInliers),
        _ => Err(ParamError(format!(
            "parameter 'centroid_source': invalid value '{s}' (expected all_valid | plane_inliers)"
        ))),
    }
}

/// An integer parameter that must not be negative, as the core's type.
fn non_negative<T: TryFrom<i64>>(name: &str, value: i64) -> Result<T, ParamError> {
    T::try_from(value).map_err(|_| {
        ParamError(format!(
            "parameter '{name}': invalid value {value} (expected an integer >= 0)"
        ))
    })
}

/// ROS arguments that take a value in the next argument (besides `-p`).
const VALUE_FLAGS: &[&str] = &[
    "-r",
    "--remap",
    "--params-file",
    "-e",
    "--enclave",
    "--log-level",
    "--log-config-file",
];

/// The `-p` / `--param` rules (`[<node>:]<name>:=<value>`) of `args`, in
/// order. Only arguments inside a `--ros-args` section count; a section ends
/// at `--` or at the end of `args`, and there may be several sections.
pub fn cli_param_rules<I, S>(args: I) -> Vec<String>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let mut rules = Vec::new();
    let mut in_ros_args = false;
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        let arg = arg.as_ref();
        if !in_ros_args {
            in_ros_args = arg == "--ros-args";
            continue;
        }
        match arg {
            "--" => in_ros_args = false,
            "-p" | "--param" => match args.next() {
                Some(rule) => rules.push(rule.as_ref().to_owned()),
                None => break,
            },
            flag if VALUE_FLAGS.contains(&flag) => {
                // Skip the flag's value, so it is never read as a flag.
                if args.next().is_none() {
                    break;
                }
            }
            _ => {}
        }
    }
    rules
}

/// Node arguments that apply the `-p` rules of `args` again, above both
/// param files: `--ros-args -p <rule>...`, or nothing when there is no rule.
/// Pass the result to rclrs `NodeOptions::arguments`.
pub fn cli_param_args<I, S>(args: I) -> Vec<String>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let rules = cli_param_rules(args);
    if rules.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(1 + 2 * rules.len());
    out.push("--ros-args".to_owned());
    for rule in rules {
        out.push("-p".to_owned());
        out.push(rule);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rules(args: &[&str]) -> Vec<String> {
        cli_param_rules(args.iter().copied())
    }

    #[test]
    fn no_ros_args_no_rules() {
        assert!(rules(&["node"]).is_empty());
        assert!(cli_param_args(["node"]).is_empty());
    }

    #[test]
    fn p_and_param_inside_ros_args() {
        assert_eq!(
            rules(&["node", "--ros-args", "-p", "a:=1", "--param", "b.c:=x"]),
            ["a:=1", "b.c:=x"]
        );
    }

    #[test]
    fn p_outside_ros_args_is_ignored() {
        assert_eq!(
            rules(&["node", "-p", "a:=1", "--ros-args", "-p", "b:=2"]),
            ["b:=2"]
        );
    }

    #[test]
    fn double_dash_ends_the_section() {
        assert_eq!(
            rules(&["node", "--ros-args", "-p", "a:=1", "--", "-p", "b:=2"]),
            ["a:=1"]
        );
    }

    #[test]
    fn several_ros_args_sections() {
        assert_eq!(
            rules(&[
                "node",
                "--ros-args",
                "-p",
                "a:=1",
                "--",
                "app",
                "-p",
                "x:=0",
                "--ros-args",
                "--param",
                "b:=2",
            ]),
            ["a:=1", "b:=2"]
        );
    }

    /// The rule is passed on unchanged, prefix included. It still has no
    /// effect on the node: rclrs 0.8 only applies `-p` rules stored under
    /// `/**` or the node's fully qualified name (doc/node-spec.md, 參數分層).
    #[test]
    fn node_name_prefix_is_passed_on_unchanged() {
        assert_eq!(
            rules(&["node", "--ros-args", "-p", "ros_node:processing.prefix:=X"]),
            ["ros_node:processing.prefix:=X"]
        );
    }

    #[test]
    fn values_of_other_flags_are_not_flags() {
        assert_eq!(
            rules(&[
                "node",
                "--ros-args",
                "-r",
                "__ns:=/t",
                "--params-file",
                "-p",
                "-p",
                "a:=1",
            ]),
            ["a:=1"]
        );
    }

    #[test]
    fn params_file_is_not_a_rule() {
        assert!(rules(&["node", "--ros-args", "--params-file", "f.yaml"]).is_empty());
    }

    #[test]
    fn trailing_p_without_value_is_dropped() {
        assert_eq!(rules(&["node", "--ros-args", "-p", "a:=1", "-p"]), ["a:=1"]);
    }

    #[test]
    fn value_is_passed_unparsed() {
        assert_eq!(
            rules(&["node", "--ros-args", "-p", "s:=a b:=c", "-p", "l:=[1, 2]"]),
            ["s:=a b:=c", "l:=[1, 2]"]
        );
    }

    #[test]
    fn args_for_the_node() {
        assert_eq!(
            cli_param_args(["node", "--ros-args", "-p", "a:=1", "--param", "b:=2"]),
            ["--ros-args", "-p", "a:=1", "-p", "b:=2"]
        );
    }
}
