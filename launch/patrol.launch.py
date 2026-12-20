import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

# tf2 before 0.25.24 has an ABBA deadlock between Buffer::waitForTransform and
# BufferCore::testTransformableRequests (ros2/geometry2#990). Every scan that AMCL or a
# costmap obstacle layer receives goes through waitForTransform, so in a long patrol the
# TF listener thread of those nodes locks up: their map->odom freezes, goal checks fail
# and recoveries drive the robot off the route.
TF2_MIN_VERSION = (0, 25, 24)


def parse_version(text):
    """'0.25.23' -> (0, 25, 23); None if it is not a dotted version."""
    m = re.fullmatch(r'\s*(\d+)\.(\d+)\.(\d+)\s*', text or '')
    return tuple(int(g) for g in m.groups()) if m else None


def installed_version(package):
    try:
        with open(os.path.join(get_package_share_directory(package), 'package.xml')) as f:
            m = re.search(r'<version>([^<]+)</version>', f.read())
    except Exception:
        return None
    return parse_version(m.group(1)) if m else None


def tf2_warnings():
    """Launch log lines for every installed tf2 package that still has the deadlock."""
    out = []
    for package in ('tf2', 'tf2_ros'):
        version = installed_version(package)
        if version is not None and version < TF2_MIN_VERSION:
            out.append(LogInfo(msg=(
                f'WARNING: {package} {".".join(map(str, version))} is installed; '
                f'{".".join(map(str, TF2_MIN_VERSION))} or newer is needed. Older tf2 '
                'deadlocks AMCL and the costmaps after a few minutes of patrol. Run: '
                'sudo apt install --only-upgrade ros-humble-tf2 ros-humble-tf2-ros')))
    return out


def generate_launch_description():
    pkg_share = get_package_share_directory('factory_security_robot')

    detector_params = os.path.join(pkg_share, 'config', 'detector_params.yaml')
    waypoints_params = os.path.join(pkg_share, 'config', 'patrol_waypoints.yaml')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_ackermann_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'factory_patrol.rviz')
    patrol_bt = os.path.join(pkg_share, 'behavior_trees', 'navigate_ackermann.xml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    launch_nav2 = LaunchConfiguration('launch_nav2')
    map_yaml = LaunchConfiguration('map')

    detector_node = Node(
        package='factory_security_robot',
        executable='dynamic_obstacle_detector',
        name='dynamic_obstacle_detector',
        output='screen',
        parameters=[detector_params, {'use_sim_time': use_sim_time}],
    )

    patrol_node = Node(
        package='factory_security_robot',
        executable='patrol_manager_node',
        name='patrol_manager_node',
        output='screen',
        parameters=[waypoints_params, {'use_sim_time': use_sim_time}],
    )

    rviz = Node(
        condition=IfCondition(LaunchConfiguration('rviz')),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    actions = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('launch_nav2', default_value='true'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg_share, 'maps', 'aws_warehouse.yaml'),
            description='Reference map: localisation, planning and the anomaly comparison'),
        DeclareLaunchArgument('rviz', default_value='true'),
        detector_node,
        patrol_node,
        rviz,
    ] + tf2_warnings()

    try:
        nav2_bringup_share = get_package_share_directory('nav2_bringup')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
                ),
                condition=IfCondition(launch_nav2),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': RewrittenYaml(
                        source_file=nav2_params,
                        param_rewrites={'default_nav_to_pose_bt_xml': patrol_bt},
                        convert_types=True),
                    'map': map_yaml,
                }.items(),
            )
        )
    except Exception:
        pass

    return LaunchDescription(actions)
