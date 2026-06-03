"""Run MoveIt demo + TF-based pick-and-place node.

Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

# Use system Python for ROS nodes (workspace venv breaks rclpy discovery if mixed).
_SYSTEM_PYTHON = "/usr/bin/python3"


def generate_launch_description():
    moveit_share = get_package_share_directory("so101_moveit_config")
    pick_place_share = get_package_share_directory("so101_pick_place")

    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([moveit_share, "launch", "demo.launch.py"])
        ),
        launch_arguments={"use_rviz": "true"}.items(),
    )

    pick_place_node = Node(
        package="so101_pick_place",
        executable="pick_and_place",
        output="screen",
        emulate_tty=True,
        parameters=[PathJoinSubstitution([pick_place_share, "config", "pick_place.yaml"])],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable(name="ROS_PYTHON_EXECUTABLE", value=_SYSTEM_PYTHON),
            demo,
            TimerAction(period=20.0, actions=[pick_place_node]),
        ]
    )
