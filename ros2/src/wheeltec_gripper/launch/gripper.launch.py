import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('wheeltec_gripper'), 'config', 'gripper.yaml')
    return LaunchDescription([
        Node(package='wheeltec_gripper', executable='gripper_node',
             name='wheeltec_gripper', parameters=[cfg], output='screen'),
    ])
