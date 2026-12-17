"""PC side: robot model (TF for the wheels) + RViz.

The ESP32 publishes odom->base_link on /tf and the wheel angles on
/joint_states; robot_state_publisher turns those into base_link->wheel TFs.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent.parent


def generate_launch_description():
    urdf = (HERE / "urdf" / "diffbot.urdf").read_text()
    rviz = LaunchConfiguration("rviz")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": urdf}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(HERE / "rviz" / "diffbot.rviz")],
            condition=IfCondition(rviz),
            output="screen",
        ),
    ])
