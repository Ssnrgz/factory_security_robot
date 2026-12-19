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
    slam_toolbox_share = get_package_share_directory('slam_toolbox')

    slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'factory_patrol.rviz')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    auto_explore = LaunchConfiguration('auto_explore', default='true')

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params,
        }.items(),
    )

    auto_mapper = Node(
        package='factory_security_robot',
        executable='auto_mapper_node',
        name='auto_mapper_node',
        output='screen',
        condition=IfCondition(auto_explore),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('auto_explore', default_value='true'),
        slam_launch,
        auto_mapper,
        rviz,
    ])
