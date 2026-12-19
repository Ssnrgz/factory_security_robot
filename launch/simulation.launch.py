import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('factory_security_robot')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    # Patrol world: the AWS Small Warehouse layout saved with a charging dock pad.
    # Its meshes are resolved as model:// URIs from the aws_robomaker_small_warehouse_world
    # package; the patrol route and maps/aws_warehouse.yaml are made for this world.
    model_paths = []
    default_world = os.path.join(pkg_share, 'worlds', 'aws_factory_saved.world')
    notices = []
    try:
        aws_share = get_package_share_directory('aws_robomaker_small_warehouse_world')
        model_paths.append(os.path.join(aws_share, 'models'))
    except Exception:
        default_world = os.path.join(pkg_share, 'worlds', 'factory_warehouse.world')
        notices.append(LogInfo(msg=(
            'aws_robomaker_small_warehouse_world is not installed: falling back to '
            'factory_warehouse.world. The patrol route and map are made for the warehouse '
            'world; install it with: sudo apt install '
            'ros-humble-aws-robomaker-small-warehouse-world')))
    world_file = LaunchConfiguration('world')

    model_paths.append('/usr/share/gazebo-11/models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    if existing_model_path:
        model_paths.append(existing_model_path)

    # Ensure Gazebo 11 OGRE shaders & media are always found (prevents RTShaderSystem crash)
    resource_paths = ['/usr/share/gazebo-11']
    existing_resource_path = os.environ.get('GAZEBO_RESOURCE_PATH', '')
    if existing_resource_path:
        resource_paths.append(existing_resource_path)

    xacro_file = os.path.join(pkg_share, 'urdf', 'fsr_rover.urdf.xacro')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    spawn_x = LaunchConfiguration('x', default='-6.39')
    spawn_y = LaunchConfiguration('y', default='9.22')
    spawn_z = LaunchConfiguration('z', default='0.01')
    spawn_yaw = LaunchConfiguration('yaw', default='-0.008')

    # value_type=str: otherwise launch_ros tries to parse the URDF as YAML and fails
    # on any comment that contains ': '.
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world_file}.items(),
    )

    gzclient = TimerAction(
        period=2.5,
        condition=IfCondition(LaunchConfiguration('gui')),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')
                )
            )
        ],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description,
        }],
    )

    spawn_entity = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-topic', 'robot_description',
                    '-entity', 'fsr_rover',
                    '-x', spawn_x,
                    '-y', spawn_y,
                    '-z', spawn_z,
                    '-Y', spawn_yaw,
                ],
                output='screen',
            )
        ],
    )

    # Objects that are not on the reference map, for testing the anomaly patrol.
    objects_dir = os.path.join(pkg_share, 'test_objects')
    with open(os.path.join(objects_dir, 'objects.yaml')) as f:
        placements = yaml.safe_load(f)
    test_objects = TimerAction(
        period=3.0,
        condition=IfCondition(LaunchConfiguration('test_objects')),
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name=f'spawn_{name}',
                arguments=[
                    '-file', os.path.join(objects_dir, f'{name}.sdf'), '-entity', name,
                    '-x', str(x), '-y', str(y), '-Y', str(yaw),
                ],
                output='screen',
            )
            for name, (x, y, yaw) in placements.items()
        ],
    )

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', ':'.join(model_paths)),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', ':'.join(resource_paths)),
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Gazebo world file'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x', default_value='-6.39'),
        DeclareLaunchArgument('y', default_value='9.22'),
        DeclareLaunchArgument('z', default_value='0.08'),
        DeclareLaunchArgument('yaw', default_value='-0.008'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start the Gazebo client (false for headless runs)'),
        DeclareLaunchArgument('test_objects', default_value='false',
                              description='Spawn the objects of test_objects/objects.yaml'),
        *notices,
        gzserver,
        robot_state_publisher,
        spawn_entity,
        test_objects,
        gzclient,
    ])
