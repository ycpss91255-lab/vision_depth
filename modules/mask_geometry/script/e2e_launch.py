from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource


def main(example, report):
    script = Path(__file__).parent
    share = Path(get_package_share_directory("mask_geometry_ros"))
    node = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(share / "launch/mask_geometry.launch.xml")),
        launch_arguments={"deploy_param_file": str(script / "e2e.param.yaml")}.items())
    client = ExecuteProcess(
        cmd=[sys.executable, str(script / "e2e_client.py"), example, report], output="screen")
    codes = {}

    def on_exit(event, context):
        codes["client" if event.action is client else "node"] = event.returncode
        if len(codes) == 1:
            return [Shutdown()]

    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=on_exit)), node, client]))
    return service.run() == 0 and codes == {"client": 0, "node": 0}


if __name__ == "__main__":
    sys.exit(not main(sys.argv[1], sys.argv[2]))
