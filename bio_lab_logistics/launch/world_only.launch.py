"""Passo 0: Avvio del solo mondo Gazebo Biology Lab Corridor (senza robot) + bridge camera overhead."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory('bio_lab_logistics')
    default_world = os.path.join(pkg_dir, 'worlds', 'bio_lab.sdf')

    world_arg = DeclareLaunchArgument('world', default_value=default_world)
    headless_arg = DeclareLaunchArgument('headless', default_value='false')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')

    gz_args = PythonExpression([
        "'-r -s ' + '", world, "' if '", headless, "'.lower() == 'true' else '-r ' + '", world, "'"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='world_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/overhead_camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
        ],
        output='screen',
    )

    return LaunchDescription([world_arg, headless_arg, gazebo, bridge])
