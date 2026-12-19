import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('factory_security_robot')

    detector_params = os.path.join(pkg_share, 'config', 'detector_params.yaml')
    waypoints_params = os.path.join(pkg_share, 'config', 'patrol_waypoints.yaml')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_ackermann_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'factory_patrol.rviz')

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
    ]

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
                    'params_file': nav2_params,
                    'map': map_yaml,
                }.items(),
            )
        )
    except Exception:
        pass

    return LaunchDescription(actions)
