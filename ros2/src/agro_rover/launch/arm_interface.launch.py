"""ros2 launch agro_rover arm_interface.launch.py   # /arm/command -> /arm/state (needs jaka_node)"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="agro_rover", executable="arm_interface", name="arm_interface", output="screen"),
    ])
