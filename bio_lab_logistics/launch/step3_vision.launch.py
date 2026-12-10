"""Passo 3: Lancia Passo 2 (Mondo + Robot + Controllore KDL Effort) + Nodi OpenCV Markerless."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory('bio_lab_logistics')
    step2_launch = os.path.join(pkg_dir, 'launch', 'step2_arm_control.launch.py')
    vision_cfg = os.path.join(pkg_dir, 'config', 'vision_params.yaml')

    control_mode_arg = DeclareLaunchArgument('control_mode', default_value='operational_space_id')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    headless_arg = DeclareLaunchArgument('headless', default_value='false')

    sim_and_arm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(step2_launch),
        launch_arguments={
            'control_mode': LaunchConfiguration('control_mode'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )

    overhead_vision = Node(
        package='bio_lab_logistics',
        executable='overhead_vision_node.py',
        name='overhead_vision_node',
        output='screen',
        parameters=[vision_cfg, {'use_sim_time': True}],
    )

    fra2mo_vision = Node(
        package='bio_lab_logistics',
        executable='fra2mo_vision_node.py',
        name='fra2mo_vision_node',
        output='screen',
        parameters=[vision_cfg, {'use_sim_time': True}],
    )

    return LaunchDescription([
        control_mode_arg,
        use_rviz_arg,
        headless_arg,
        sim_and_arm,
        overhead_vision,
        fra2mo_vision,
    ])
