"""ros2 launch jaka_ros jaka.launch.py                 # real robot at 10.5.5.100
   ros2 launch jaka_ros jaka.launch.py mock:=true      # fake robot on localhost
   ros2 launch jaka_ros jaka.launch.py robot_ip:=1.2.3.4
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    mock = LaunchConfiguration("mock")
    robot_ip = LaunchConfiguration("robot_ip")
    ip = PythonExpression(["'127.0.0.1' if '", mock, "' == 'true' else '", robot_ip, "'"])
    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="false"),
        DeclareLaunchArgument("robot_ip", default_value="10.5.5.100"),
        Node(package="jaka_ros", executable="mock_robot", name="mock_robot",
             output="screen", condition=IfCondition(mock)),
        Node(package="jaka_ros", executable="jaka_node", name="jaka", output="screen",
             parameters=[{"robot_ip": ip}]),
    ])
