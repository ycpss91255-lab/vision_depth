use std::process::ExitCode;

use mask_geometry_ros::ready;

const USAGE: &str = "usage: node_ready <node full name>   (e.g. node_ready /vision/mask_geometry)
Exit 0 when the node is ready, 1 when not, 2 on a usage error.
Ready file: $ROS_NODE_READY_DIR (default /tmp/ros_node_ready)/<name without the leading /, / as .>";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let name = match args.as_slice() {
        [name] if name != "-h" && name != "--help" => name,
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let Some(file) = ready::ready_file(name) else {
        eprintln!("node_ready: invalid node name '{name}'\n{USAGE}");
        return ExitCode::from(2);
    };
    if ready::is_ready(&file) {
        ExitCode::SUCCESS
    } else {
        eprintln!("node_ready: {name} is not ready ({})", file.display());
        ExitCode::FAILURE
    }
}
