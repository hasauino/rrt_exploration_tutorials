"""Simulate a TurtleBot3 with a 2D lidar, SLAM and Nav2 in a closed world."""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# Worlds the robot cannot leave: name -> (package, file, start x, start y)
WORLDS = {
    'house': ('rrt_exploration_tutorials', 'house.sdf.xacro', '-2.0', '-2.0'),
    'large_house': ('rrt_exploration_tutorials', 'large_house.sdf.xacro', '0.0', '0.0'),
    'depot': ('rrt_exploration_tutorials', 'depot.sdf.xacro', '-8.0', '0.0'),
    'sandbox': ('nav2_minimal_tb3_sim', 'tb3_sandbox.sdf.xacro', '-2.0', '-0.5'),
}


def write_slam_params(default_file, path):
    """Write the default parameters of slam_toolbox to path, but with a new map every second."""
    with open(os.path.join(get_package_share_directory('slam_toolbox'), 'config',
                           default_file)) as file:
        params = yaml.safe_load(file)
    for node in params.values():
        node['ros__parameters']['map_update_interval'] = 1.0
    with open(path, 'w') as file:
        yaml.safe_dump(params, file)


def launch_simulation(context):
    """Start Nav2's TurtleBot3 simulation in the chosen world."""
    world = LaunchConfiguration('world').perform(context)
    if world in WORLDS:
        package, filename, start_x, start_y = WORLDS[world]
        world = os.path.join(get_package_share_directory(package), 'worlds', filename)
    elif os.path.isfile(world):
        start_x, start_y = '0.0', '0.0'
    else:
        raise RuntimeError(
            f"Unknown world '{world}': use one of {', '.join(WORLDS)}, or a path to an SDF file")

    temp_dir = tempfile.TemporaryDirectory(prefix='rrt_exploration_')
    slam_params = os.path.join(temp_dir.name, 'slam_toolbox.yaml')
    write_slam_params('mapper_params_online_sync.yaml', slam_params)
    launch_file = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'tb3_simulation_launch.py')
    return [RegisterEventHandler(
        OnShutdown(on_shutdown=lambda *_: temp_dir.cleanup())
    ), IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={
            'slam': 'True',
            'slam_params_file': slam_params,
            'world': world,
            'namespace': LaunchConfiguration('namespace'),
            'headless': LaunchConfiguration('headless'),
            'params_file': LaunchConfiguration('params_file'),
            'robot_sdf': os.path.join(
                get_package_share_directory('rrt_exploration_tutorials'),
                'urdf', 'turtlebot3_waffle.sdf.xacro'),
            'x_pose': LaunchConfiguration('x_pose').perform(context) or start_x,
            'y_pose': LaunchConfiguration('y_pose').perform(context) or start_y,
            'yaw': LaunchConfiguration('yaw'),
            # RViz is started below: Nav2's own RViz launch stops everything when RViz exits.
            'use_rviz': 'False',
            # Started below with the detailed model: Nav2's launch always uses its simplified one.
            'use_robot_state_pub': 'False',
        }.items(),
    )]


def generate_launch_description():
    """Declare the launch arguments and start the simulation and RViz."""
    share_dir = get_package_share_directory('rrt_exploration_tutorials')
    turtlebot3_dir = get_package_share_directory('turtlebot3_gazebo')
    with open(os.path.join(turtlebot3_dir, 'urdf', 'turtlebot3_waffle.urdf')) as urdf:
        robot_description = urdf.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='house',
            description=f"World to load: {', '.join(WORLDS)}, or a path to an SDF file"),
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Namespace for the robot, for example robot_1'),
        DeclareLaunchArgument(
            'headless', default_value='False',
            description='Run Gazebo without its window'),
        DeclareLaunchArgument(
            'use_rviz', default_value='True',
            description='Start RViz'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share_dir, 'params', 'nav2_params.yaml'),
            description='Nav2 parameters file'),
        DeclareLaunchArgument(
            'x_pose', default_value='',
            description='Start x in the world; empty uses the default for the world'),
        DeclareLaunchArgument(
            'y_pose', default_value='',
            description='Start y in the world; empty uses the default for the world'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0',
            description='Start heading in radians'),
        # Let Gazebo find the house model and the robot meshes
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(turtlebot3_dir, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(turtlebot3_dir)),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=LaunchConfiguration('namespace'),
            parameters=[{'use_sim_time': True, 'robot_description': robot_description}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            output='screen',
        ),
        # Before the simulation: the included launch file sets use_rviz to False.
        Node(
            package='rviz2',
            executable='rviz2',
            namespace=LaunchConfiguration('namespace'),
            arguments=['-d', os.path.join(share_dir, 'rviz', 'exploration.rviz')],
            parameters=[{'use_sim_time': True}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen',
        ),
        OpaqueFunction(function=launch_simulation),
    ])
