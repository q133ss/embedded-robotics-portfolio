"""Bring up the robot, Gazebo and the chosen autonomy stack."""
import importlib.util
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch_ros.actions import Node
import xacro


def share(package, relative=''):
    return Path(get_package_share_directory(package)) / relative


def option(context, name):
    return context.launch_configurations[name]


def enabled(context, name):
    value = option(context, name).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} expects true or false')
    return value == 'true'


def lifecycle(name, nodes):
    return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name=name, output='screen', parameters=[{
                    'use_sim_time': True, 'autostart': True, 'node_names': nodes,
                    'bond_timeout': 8.0,
                }])


def navigation(mode, params, map_path):
    services = [
        ('nav2_controller', 'controller_server', 'controller_server'),
        ('nav2_smoother', 'smoother_server', 'smoother_server'),
        ('nav2_planner', 'planner_server', 'planner_server'),
        ('nav2_behaviors', 'behavior_server', 'behavior_server'),
        ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother'),
        ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
    ]
    actions = []
    if mode == 'nav':
        actions.extend([
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[{'use_sim_time': True, 'yaml_filename': map_path}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[params, {'use_sim_time': True}]),
            lifecycle('lifecycle_manager_localization', ['map_server', 'amcl']),
        ])
    else:
        actions.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                            name='slam_toolbox', output='screen', parameters=[
                                str(share('amr_bringup', 'config/slam.yaml')),
                                {'use_lifecycle_manager': True},
                            ]))
        actions.append(lifecycle('lifecycle_manager_slam', ['slam_toolbox']))

    for package, executable, name in services:
        remappings = [('cmd_vel', 'cmd_vel_nav')] if name in (
            'controller_server', 'behavior_server', 'velocity_smoother',
        ) else []
        overrides = {'use_sim_time': True}
        if name == 'bt_navigator' and mode == 'nav':
            overrides['default_nav_to_pose_bt_xml'] = str(
                share('amr_bringup', 'config/navigate.xml'))
        actions.append(Node(package=package, executable=executable, name=name,
                            parameters=[params, overrides],
                            remappings=remappings, output='screen'))
    actions.append(lifecycle('lifecycle_manager_navigation', [item[2] for item in services]))
    return actions


def build_launch(context):
    mode = option(context, 'mode')
    if mode not in ('sim', 'slam', 'nav'):
        raise ValueError('mode must be sim, slam or nav')
    map_path = option(context, 'map')
    if mode == 'nav' and not Path(map_path).is_file():
        raise ValueError(f'Navigation map does not exist: {map_path}')
    config = share('amr_bringup', 'config')
    scene_spec = importlib.util.spec_from_file_location(
        'engineering_center', share('amr_gazebo', 'scripts/engineering_center.py'))
    scene = importlib.util.module_from_spec(scene_spec)
    scene_spec.loader.exec_module(scene)

    generated = tempfile.TemporaryDirectory(prefix='engineering-center-')
    world = Path(generated.name) / 'engineering_center.sdf'
    world.write_text(scene.make_world(shadows=enabled(context, 'shadows')), encoding='utf-8')
    description = xacro.process_file(str(share('amr_description', 'urdf/amr.urdf.xacro')),
                                     mappings={'controllers': str(config / 'controllers.yaml'),
                                               'camera': option(context, 'camera')}).toxml()
    urdf = Path(generated.name) / 'amr.urdf'
    urdf.write_text(description, encoding='utf-8')

    gui = enabled(context, 'gui')
    sim_command = ['gz', 'sim', '-v', '2', '--force-version', '8']
    gazebo = ExecuteProcess(
        cmd=[*sim_command, '-r', '-s', '--headless-rendering', str(world)],
        output='screen', name='gazebo_server')
    gazebo_gui = ExecuteProcess(
        cmd=[*sim_command, '-g', '--gui-config', str(share('amr_gazebo', 'gui/amr.config'))],
        output='screen', name='gazebo_gui')

    def cleanup(_context):
        generated.cleanup()
        return []

    spawn_x, spawn_y, spawn_yaw = scene.SPAWN
    spawn = Node(package='ros_gz_sim', executable='create', name='spawn_amr', output='screen',
                 arguments=['-world', 'engineering_center', '-name', 'amr', '-file', str(urdf),
                            '-x', str(spawn_x), '-y', str(spawn_y), '-z', '0.012',
                            '-Y', str(spawn_yaw)])
    spawners = Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=['joint_state_broadcaster', 'drive_controller',
                               '--controller-manager-timeout', '90',
                               '--switch-timeout', '25', '--service-call-timeout', '30'])

    def after_spawn(event, _context):
        if event.returncode != 0:
            return [Shutdown(reason='Could not spawn the AMR')]
        return [spawners]

    def after_gazebo(_event, launch_context):
        if not launch_context.is_shutdown:
            return [Shutdown(reason='Gazebo exited')]
        return []

    def after_spawners(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason='Could not activate ROS 2 Control')]
        return [gazebo_gui] if gui else []

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=spawners, on_exit=after_spawners)),
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=after_gazebo)),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'use_sim_time': True, 'robot_description': description}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='amr_sim_bridge',
             output='screen', parameters=[{'config_file': str(config / 'bridge.yaml')}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[str(config / 'ekf.yaml')],
             remappings=[('odometry/filtered', '/odom')]),
        Node(package='amr_gazebo', executable='status_beacon',
             parameters=[{'use_sim_time': True}]),
        spawn,
    ]
    if mode != 'sim':
        actions.extend(navigation(mode, str(config / 'nav2.yaml'), map_path))
    if mode == 'slam' and enabled(context, 'explore'):
        actions.append(Node(package='amr_slam', executable='frontier_explorer', output='screen',
                            parameters=[{'use_sim_time': True}]))
    if enabled(context, 'rviz'):
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(share('amr_bringup', 'rviz/amr.rviz'))],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='slam',
                              description='sim, slam, or nav with a saved map'),
        DeclareLaunchArgument('map', default_value=str(share('amr_bringup', 'maps/engineering_center.yaml')),
                              description='Occupancy map YAML for nav mode'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('explore', default_value='true',
                              description='Choose reachable unknown frontiers in slam mode'),
        DeclareLaunchArgument('shadows', default_value='false',
                              description='Render shadows for portfolio capture'),
        OpaqueFunction(function=build_launch),
    ])
