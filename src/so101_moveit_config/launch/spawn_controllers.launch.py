"""Spawn ros2_control controllers one at a time (avoids spawner race).

Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>
"""
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("so101_with_cameras", package_name="so101_moveit_config")
        .to_moveit_configs()
    )
    controller_names = list(
        moveit_config.trajectory_execution.get("moveit_simple_controller_manager", {}).get(
            "controller_names", []
        )
    )

    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "60"],
        output="screen",
    )

    ld = LaunchDescription(
        [
            TimerAction(period=3.0, actions=[joint_state_spawner]),
        ]
    )

    previous = joint_state_spawner
    for name in controller_names + ["gripper_controller"]:
        spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager-timeout", "60"],
            output="screen",
        )
        ld.add_action(
            RegisterEventHandler(
                OnProcessExit(target_action=previous, on_exit=[spawner])
            )
        )
        previous = spawner

    return ld
