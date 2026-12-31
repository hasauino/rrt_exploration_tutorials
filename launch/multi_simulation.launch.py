"""Simulate several TurtleBot3s with Nav2 that build one map together, using slam_toolbox."""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, GroupAction,
    IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
import yaml

# name -> (package, file, start poses in the world). The first robots of the list are used.
WORLDS = {
    'large_house': ('rrt_exploration_tutorials', 'large_house.sdf.xacro',
                    [(-1.0, 0.0, 3.1416), (1.0, 0.0, 0.0), (3.0, 0.0, 0.0)]),
    'house': ('rrt_exploration_tutorials', 'house.sdf.xacro',
              [(-2.0, -2.0, 0.0), (4.0, 1.0, 3.1416), (-1.0, -3.0, 0.0)]),
}
TF_REMAPPINGS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def static_transform(name, parent, child, pose=(0.0, 0.0, 0.0), **kwargs):
    """Publish a constant transform."""
    x, y, yaw = pose
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                   '--frame-id', parent, '--child-frame-id', child],
        **kwargs,
    )


def include(package, launch_file, arguments):
    """Include a launch file without leaking its arguments into the other robots."""
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())])


def write_slam_params(default_file, path):
    """Write the default parameters of slam_toolbox to path, but with a new map every second."""
    with open(os.path.join(get_package_share_directory('slam_toolbox'), 'config',
                           default_file)) as file:
        params = yaml.safe_load(file)
    for node in params.values():
        node['ros__parameters']['map_update_interval'] = 1.0
    with open(path, 'w') as file:
        yaml.safe_dump(params, file)


def launch_robot(name, pose, bridge_config, slam_params, params_file):
    """Spawn a robot and start its SLAM and Nav2."""
    share_dir = get_package_share_directory('rrt_exploration_tutorials')
    turtlebot3_dir = get_package_share_directory('turtlebot3_gazebo')
    with open(os.path.join(turtlebot3_dir, 'urdf', 'turtlebot3_waffle.urdf')) as urdf:
        robot_description = urdf.read()
    robot_sdf = os.path.join(share_dir, 'urdf', 'turtlebot3_waffle.sdf.xacro')
    x, y, yaw = pose
    return [
        Node(
            package='ros_gz_sim',
            executable='create',
            namespace=name,
            arguments=['-name', name,
                       '-string', Command(['xacro namespace:=', name, ' ', robot_sdf]),
                       '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            namespace=name,
            parameters=[{'config_file': bridge_config, 'expand_gz_topic_names': True,
                         'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=name,
            parameters=[{'use_sim_time': True, 'robot_description': robot_description}],
            remappings=TF_REMAPPINGS,
            output='screen',
        ),
        # Tells SLAM where the robot starts. The other robots' scans are placed relative to this.
        static_transform(
            'start_pose', 'global_odom', 'odom', pose, namespace=name, remappings=TF_REMAPPINGS),
        include('slam_toolbox', 'online_async_decentralized_multirobot_launch.py', {
            'namespace': name,
            'slam_params_file': slam_params,
            'use_sim_time': 'true',
        }),
        include('nav2_bringup', 'bringup_launch.py', {
            'namespace': name,
            'use_localization': 'False',  # SLAM does it
            'use_keepout_zones': 'False',
            'use_speed_zones': 'False',
            'use_sim_time': 'True',
            'params_file': params_file,
        }),
    ]


def launch_simulation(context):
    """Start Gazebo, the robots and RViz."""
    world = LaunchConfiguration('world').perform(context)
    if world not in WORLDS:
        raise RuntimeError(f"Unknown world '{world}': use one of {', '.join(WORLDS)}")
    package, filename, start_poses = WORLDS[world]
    robots = LaunchConfiguration('robots').perform(context).split(',')
    if len(robots) > len(start_poses):
        raise RuntimeError(f"'{world}' has start poses for {len(start_poses)} robots")
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    params_file = LaunchConfiguration('params_file').perform(context)

    temp_dir = tempfile.TemporaryDirectory(prefix='rrt_exploration_')
    world_sdf = os.path.join(temp_dir.name, 'world.sdf')
    # Nav2's bridge configuration has the clock too. With one clock bridge per robot, the messages
    # arrive out of order, and every jump back in time clears the transforms.
    with open(os.path.join(get_package_share_directory('nav2_minimal_tb3_sim'), 'configs',
                           'turtlebot3_waffle_bridge.yaml')) as file:
        topics = [topic for topic in yaml.safe_load(file) if topic['topic_name'] != '/clock']
    bridge_config = os.path.join(temp_dir.name, 'bridge.yaml')
    with open(bridge_config, 'w') as file:
        yaml.safe_dump(topics, file)

    slam_params = os.path.join(temp_dir.name, 'slam_toolbox.yaml')
    write_slam_params('mapper_params_online_multi_async.yaml', slam_params)

    make_world = ExecuteProcess(cmd=[
        'xacro', '-o', world_sdf, f'headless:={headless}',
        os.path.join(get_package_share_directory(package), 'worlds', filename)])
    gazebo = [ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world_sdf], output='screen')]
    if not headless:
        gazebo.append(ExecuteProcess(cmd=['gz', 'sim', '-g'], output='screen'))
    actions = [
        make_world,
        RegisterEventHandler(OnProcessExit(target_action=make_world, on_exit=gazebo)),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: temp_dir.cleanup())),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen',
        ),
    ]
    for name, pose in zip(robots, start_poses):
        actions += launch_robot(name, pose, bridge_config, slam_params, params_file)

    if LaunchConfiguration('use_rviz').perform(context).lower() == 'true':
        # RViz uses the transforms of the first robot. Its map is the shared one, so it is also
        # where the frames that rrt_exploration uses outside of the robots' namespaces are.
        first = f'/{robots[0]}'
        remappings = [('/tf', f'{first}/tf'), ('/tf_static', f'{first}/tf_static')]
        actions += [
            static_transform(f'rviz_{frame.replace("/", "_")}', 'map', frame,
                             remappings=remappings)
            for frame in ['world', *(f'{name}/map' for name in robots)]]
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(get_package_share_directory('rrt_exploration_tutorials'),
                                          'rviz', 'multi_exploration.rviz')],
            parameters=[{'use_sim_time': True}],
            remappings=remappings,
            output='screen',
        ))
    return actions


def generate_launch_description():
    """Declare the launch arguments and start the simulation."""
    share_dir = get_package_share_directory('rrt_exploration_tutorials')
    turtlebot3_dir = get_package_share_directory('turtlebot3_gazebo')
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='large_house',
            description=f"World to load: {', '.join(WORLDS)}"),
        DeclareLaunchArgument(
            'robots', default_value='robot_1,robot_2',
            description='Namespaces of the robots'),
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
        # Let Gazebo find the house model and the robot meshes
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(turtlebot3_dir, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(turtlebot3_dir)),
        OpaqueFunction(function=launch_simulation),
    ])
