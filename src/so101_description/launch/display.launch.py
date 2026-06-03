#!/usr/bin/env python3
# Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>
"""Display SO101 + optional cameras in RViz2."""

import os
import re
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


def _vendor_urdf_path() -> str:
    share = get_package_share_directory('so101_description')
    installed = os.path.join(share, 'urdf', 'vendor', 'so101_new_calib.urdf')
    if os.path.isfile(installed):
        return installed
    raise FileNotFoundError(
        'SO101 vendor URDF not found. Build so101_description: colcon build --packages-select so101_description'
    )


def _patch_mesh_paths(urdf_text: str) -> str:
    return urdf_text.replace(
        'filename="assets/',
        'filename="package://so101_description/meshes/',
    )


def _strip_robot_wrapper(xml: str) -> str:
    xml = re.sub(r'<\?xml[^>]*\?>\s*', '', xml)
    xml = re.sub(r'<robot[^>]*>\s*', '', xml, count=1)
    xml = re.sub(r'\s*</robot>\s*$', '', xml)
    return xml.strip()


def _merge_robot_descriptions(vendor_urdf: str, extras_xacro: str, camera_mode: str) -> str:
    with open(vendor_urdf, 'r', encoding='utf-8') as f:
        vendor = _patch_mesh_paths(f.read())

    cmd = [
        'xacro',
        extras_xacro,
        f'camera_mode:={camera_mode}',
    ]
    extras = subprocess.check_output(cmd, text=True)
    vendor_body = _strip_robot_wrapper(vendor)
    extras_body = _strip_robot_wrapper(extras)

    return (
        '<?xml version="1.0"?>\n'
        '<robot name="so101_with_cameras">\n'
        f'{extras_body}\n'
        f'{vendor_body}\n'
        '</robot>\n'
    )


def generate_launch_description():
    pkg_share = get_package_share_directory('so101_description')
    extras_xacro = os.path.join(pkg_share, 'urdf', 'so101_extras.urdf.xacro')

    camera_mode_arg = DeclareLaunchArgument(
        'camera_mode',
        default_value='overhead',
        description='none | overhead | eye_in_hand | both',
    )
    def setup_nodes(context, *args, **kwargs):
        mode = context.launch_configurations['camera_mode']
        urdf = _merge_robot_descriptions(_vendor_urdf_path(), extras_xacro, mode)
        nodes = [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                output='screen',
                parameters=[{'robot_description': urdf}],
            ),
            Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                name='joint_state_publisher_gui',
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', os.path.join(pkg_share, 'rviz', 'so101_cameras.rviz')],
            ),
        ]

        return nodes

    return LaunchDescription([
        camera_mode_arg,
        OpaqueFunction(function=setup_nodes),
    ])
