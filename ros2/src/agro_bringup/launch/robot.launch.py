"""Start the whole manipulator: JAKA arm + WHEELTEC gripper + tomato vision.

  ros2 launch agro_bringup robot.launch.py                        # real arm + real gripper
  ros2 launch agro_bringup robot.launch.py mock:=true gripper:=false   # offline, no hardware
  ros2 launch agro_bringup robot.launch.py robot_ip:=1.2.3.4
  ros2 launch agro_bringup robot.launch.py vision:=false        # without the camera
  ros2 launch agro_bringup robot.launch.py rover:=false         # without /arm/command, /arm/state

Calibration files, if present, are published as static TF:
  calibration/camera_tcp.yaml  (calibration/handeye.py)     jaka_tcp -> camera_color_optical_frame
  calibration/gripper_tcp.yaml (calibration/gripper_tcp.py) jaka_tcp -> gripper_tip (closed fingertips)
"""
import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def project_root():
    if os.environ.get("AGRO_ROOT"):
        return Path(os.environ["AGRO_ROOT"])
    here = Path(__file__).resolve()  # .../diploma/ros2_ws/src/agro_bringup/launch/robot.launch.py
    return here.parents[4] if here.parents[3].name == "ros2_ws" else Path.home() / "diploma"


def static_tf(file_name, what):
    """static TF from a calibration file (calibration/*.yaml), or a note if there is none yet."""
    f = project_root() / "calibration" / file_name
    if not f.exists():
        print(f"[agro_bringup] no {what} calibration ({f}): frame not published")
        return []
    c = yaml.safe_load(f.read_text())
    t, q = c["translation"], c["rotation"]
    args = ["--x", t["x"], "--y", t["y"], "--z", t["z"], "--qx", q["x"], "--qy", q["y"], "--qz", q["z"],
            "--qw", q["w"], "--frame-id", c["parent_frame"], "--child-frame-id", c["child_frame"]]
    return [Node(package="tf2_ros", executable="static_transform_publisher",
                 name=f"{c['child_frame']}_tf", arguments=[str(a) for a in args], output="log")]


def generate_launch_description():
    def include(pkg, file, **args):
        path = os.path.join(get_package_share_directory(pkg), "launch", file)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="false", description="use fake JAKA on localhost"),
        DeclareLaunchArgument("robot_ip", default_value="10.5.5.100"),
        DeclareLaunchArgument("gripper", default_value="true", description="start the gripper driver"),
        DeclareLaunchArgument("vision", default_value="true", description="start RealSense + YOLO detector"),
        DeclareLaunchArgument("rover", default_value="true",
                              description="start arm_interface (rover contract /arm/command, /arm/state)"),
        include("jaka_ros", "jaka.launch.py",
                mock=LaunchConfiguration("mock"), robot_ip=LaunchConfiguration("robot_ip")),
        GroupAction([include("wheeltec_gripper", "gripper.launch.py")],
                    condition=IfCondition(LaunchConfiguration("gripper"))),
        GroupAction([include("tomato_vision", "vision.launch.py")],
                    condition=IfCondition(LaunchConfiguration("vision"))),
        GroupAction([include("agro_rover", "arm_interface.launch.py")],
                    condition=IfCondition(LaunchConfiguration("rover"))),
        *static_tf("camera_tcp.yaml", "camera"),        # jaka_tcp -> camera_color_optical_frame
        *static_tf("gripper_tcp.yaml", "gripper"),      # jaka_tcp -> gripper_tip
    ])
