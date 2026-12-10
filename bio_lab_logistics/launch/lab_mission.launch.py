"""Passo 5 (Master Configurable Launch): Avvia l'intera missione collaborativa Armando + Fra2mo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory('bio_lab_logistics')
    step4_launch = os.path.join(pkg_dir, 'launch', 'step4_navigation.launch.py')
    mission_cfg = os.path.join(pkg_dir, 'config', 'mission_params.yaml')

    vial_color_arg = DeclareLaunchArgument(
        'vial_color', default_value='red', description='Target lab vial: red | yellow | blue'
    )
    control_mode_arg = DeclareLaunchArgument(
        'control_mode',
        default_value='operational_space_id',
        description='Arm effort control law: operational_space_id | cartesian_impedance',
    )
    auto_start_arg = DeclareLaunchArgument(
        'auto_start', default_value='false', description='Automatically launch mission on startup'
    )
    fine_align_arg = DeclareLaunchArgument(
        'enable_fine_alignment',
        default_value='false',
        description='Enable optional extra fine alignment step after IBVS docking',
    )
    record_metrics_arg = DeclareLaunchArgument(
        'record_metrics', default_value='true', description='Record CSV telemetry for KPI plots'
    )
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    headless_arg = DeclareLaunchArgument('headless', default_value='false')

    prev_steps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(step4_launch),
        launch_arguments={
            'control_mode': LaunchConfiguration('control_mode'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )

    gripper_srv = Node(
        package='bio_lab_logistics',
        executable='gripper_service_node.py',
        name='gripper_service_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    coordinator = Node(
        package='bio_lab_logistics',
        executable='lab_coordinator.py',
        name='lab_coordinator',
        output='screen',
        parameters=[
            mission_cfg,
            {
                'use_sim_time': True,
                'default_vial_color': LaunchConfiguration('vial_color'),
                'auto_start': LaunchConfiguration('auto_start'),
                'enable_fine_alignment': LaunchConfiguration('enable_fine_alignment'),
                'record_metrics': LaunchConfiguration('record_metrics'),
            },
        ],
    )

    return LaunchDescription([
        vial_color_arg,
        control_mode_arg,
        auto_start_arg,
        fine_align_arg,
        record_metrics_arg,
        use_rviz_arg,
        headless_arg,
        prev_steps,
        gripper_srv,
        coordinator,
    ])
