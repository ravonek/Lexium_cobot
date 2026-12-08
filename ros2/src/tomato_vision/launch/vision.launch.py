"""ros2 launch tomato_vision vision.launch.py
   ros2 launch tomato_vision vision.launch.py weights:=/path/best.pt conf:=0.5 device:=cpu

The node needs ultralytics/torch, which live in vision/.venv (not in system python),
so it is started with that interpreter (launch arg `python`, default $AGRO_VISION_PYTHON
or vision/.venv/bin/python; in the Docker image it is /opt/vision-venv/bin/python).
Default paths assume the workspace was built with `colcon build --symlink-install`
(then this file resolves to ros2_ws/src/...), or set env AGRO_ROOT=/path/to/diploma.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def project_root():
    if os.environ.get("AGRO_ROOT"):
        return Path(os.environ["AGRO_ROOT"])
    here = Path(__file__).resolve()  # .../diploma/ros2_ws/src/tomato_vision/launch/vision.launch.py
    return here.parents[4] if here.parents[3].name == "ros2_ws" else Path.home() / "diploma"


def generate_launch_description():
    root = project_root()
    cfg = os.path.join(get_package_share_directory("tomato_vision"), "config", "vision.yaml")
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("python", default_value=os.environ.get(
            "AGRO_VISION_PYTHON", str(root / "vision" / ".venv" / "bin" / "python"))),
        DeclareLaunchArgument("weights", default_value=str(
            root / "vision" / "runs" / "laptop_yolo11n-seg_640" / "weights" / "best.pt")),
        DeclareLaunchArgument("conf", default_value="0.4"),
        DeclareLaunchArgument("device", default_value="", description="'' auto, 'cpu', '0' = GPU"),
        Node(package="tomato_vision", executable="vision_node", name="tomato_vision",
             output="screen", prefix=arg("python"),
             parameters=[cfg, {"weights": arg("weights"), "conf": arg("conf"),
                               "device": arg("device")}]),
    ])
