"""Passo 2: Lancia Passo 1 (Mondo + Robot) + Controllore C++ KDL Cartesiano in Effort."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory('bio_lab_logistics')
    step1_launch = os.path.join(pkg_dir, 'launch', 'step1_robots.launch.py')
    kdl_cfg = os.path.join(pkg_dir, 'config', 'kdl_effort_params.yaml')

    control_mode_arg = DeclareLaunchArgument(
        'control_mode',
        default_value='operational_space_id',
        description='Effort control law: operational_space_id | cartesian_impedance',
    )
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    headless_arg = DeclareLaunchArgument('headless', default_value='false')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(step1_launch),
        launch_arguments={
            'use_rviz': LaunchConfiguration('use_rviz'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )

    kdl_controller = Node(
        package='bio_lab_logistics',
        executable='armando_cartesian_effort',
        name='armando_cartesian_effort',
        output='screen',
        parameters=[
            kdl_cfg,
            {'use_sim_time': True, 'control_mode': LaunchConfiguration('control_mode')},
        ],
    )

    return LaunchDescription([control_mode_arg, use_rviz_arg, headless_arg, sim, kdl_controller])
