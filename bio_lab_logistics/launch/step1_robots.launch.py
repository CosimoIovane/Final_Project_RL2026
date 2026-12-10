"""Passo 1: Mondo Biology Lab Corridor + Spawn di Armando (Fortress Effort) + Fra2mo + Bridge + RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory('bio_lab_logistics')

    default_world = os.path.join(pkg_dir, 'worlds', 'bio_lab.sdf')
    armando_xacro = os.path.join(pkg_dir, 'urdf', 'armando_fortress.urdf.xacro')
    fra2mo_xacro = os.path.join(pkg_dir, 'urdf', 'fra2mo_lab.urdf.xacro')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'step1.rviz')

    world_arg = DeclareLaunchArgument('world', default_value=default_world)
    headless_arg = DeclareLaunchArgument('headless', default_value='false')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    fra2mo_x_arg = DeclareLaunchArgument('fra2mo_x', default_value='0.12')
    fra2mo_y_arg = DeclareLaunchArgument('fra2mo_y', default_value='-1.10')
    fra2mo_yaw_arg = DeclareLaunchArgument('fra2mo_yaw', default_value='1.48')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    fra2mo_x = LaunchConfiguration('fra2mo_x')
    fra2mo_y = LaunchConfiguration('fra2mo_y')
    fra2mo_yaw = LaunchConfiguration('fra2mo_yaw')

    gz_args = PythonExpression([
        "'-r -s ' + '", world, "' if '", headless, "'.lower() == 'true' else '-r ' + '", world, "'"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    armando_desc = ParameterValue(Command(['xacro ', armando_xacro]), value_type=str)
    fra2mo_desc = ParameterValue(Command(['xacro ', fra2mo_xacro]), value_type=str)

    # IMPORTANT: Keep node name 'robot_state_publisher' for Armando so ign_ros2_control finds it
    armando_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': armando_desc, 'use_sim_time': True}],
    )

    fra2mo_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='fra2mo_robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': fra2mo_desc, 'use_sim_time': True}],
        remappings=[
            ('/robot_description', '/fra2mo/robot_description'),
            ('/joint_states', '/fra2mo/joint_states'),
        ],
    )

    # OdometryPublisher on Fra2mo publishes world -> base_footprint TF directly via /fra2mo/tf -> /tf

    # Spawn robots
    spawn_armando = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_armando',
        output='screen',
        arguments=['-name', 'armando', '-topic', '/robot_description', '-x', '0.0', '-y', '0.0', '-z', '0.0'],
    )

    spawn_fra2mo = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_fra2mo',
        output='screen',
        arguments=[
            '-name', 'fra2mo',
            '-topic', '/fra2mo/robot_description',
            '-x', fra2mo_x, '-y', fra2mo_y, '-z', '0.04',
            '-Y', fra2mo_yaw,
        ],
    )

    # Spawn Armando controllers sequentially after Armando is spawned
    spawn_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    spawn_effort = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['effort_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    load_jsb = RegisterEventHandler(OnProcessExit(target_action=spawn_armando, on_exit=[spawn_jsb]))
    load_effort = RegisterEventHandler(OnProcessExit(target_action=spawn_jsb, on_exit=[spawn_effort]))

    # ROS <-> Ignition Bridge
    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        '/overhead_camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
        '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
        '/fra2mo/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
        '/fra2mo/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
        '/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
        '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        '/model/fra2mo/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        '/fra2mo/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
        '/fra2mo/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
    ]
    for robot in ('armando', 'fra2mo'):
        for vial in ('vial_red', 'vial_yellow', 'vial_blue'):
            for act in ('attach', 'detach'):
                bridge_args.append(f'/{robot}/{act}_{vial}@std_msgs/msg/Empty]ignition.msgs.Empty')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bio_lab_bridge',
        arguments=bridge_args,
        remappings=[('/fra2mo/tf', '/tf')],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='log',
        condition=IfCondition(use_rviz),
    )

    initial_detach = Node(
        package='bio_lab_logistics',
        executable='initial_detach.py',
        name='initial_detach_node',
        output='screen',
    )

    return LaunchDescription([
        world_arg, headless_arg, use_rviz_arg, fra2mo_x_arg, fra2mo_y_arg, fra2mo_yaw_arg,
        gazebo, armando_rsp, fra2mo_rsp,
        bridge, spawn_armando, spawn_fra2mo, load_jsb, load_effort, initial_detach, rviz,
    ])
