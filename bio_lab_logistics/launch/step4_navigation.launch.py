"""Passo 4: Lancia Passo 3 (Mondo + Robot + Arm KDL + Visione) + VisualNavServer per Fra2mo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory('bio_lab_logistics')
    step3_launch = os.path.join(pkg_dir, 'launch', 'step3_vision.launch.py')
    nav_cfg = os.path.join(pkg_dir, 'config', 'nav_params.yaml')

    control_mode_arg = DeclareLaunchArgument('control_mode', default_value='operational_space_id')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    headless_arg = DeclareLaunchArgument('headless', default_value='false')

    prev_steps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(step3_launch),
        launch_arguments={
            'control_mode': LaunchConfiguration('control_mode'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )

    nav_server = Node(
        package='bio_lab_logistics',
        executable='visual_nav_server.py',
        name='visual_nav_server',
        output='screen',
        parameters=[nav_cfg, {'use_sim_time': True}],
    )

    return LaunchDescription([
        control_mode_arg,
        use_rviz_arg,
        headless_arg,
        prev_steps,
        nav_server,
    ])
