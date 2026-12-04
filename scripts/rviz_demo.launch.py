"""RViz 演示显示：robot_state_publisher(读 /tmp/demo_arm.urdf) + rviz2。"""
import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = "/tmp/demo_arm.urdf"
    with open(urdf_path, "r") as f:
        robot_description = f.read()
    rviz_cfg = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "demo.rviz")
    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_cfg],
            output="screen",
        ),
    ])
