import importlib.util
import math
import os
from pathlib import Path
import shutil
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.actions import Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def flag(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} expects true or false')
    return value == 'true'


def load_config(default, override):
    config = yaml.safe_load(default.read_text(encoding='utf-8'))
    if override:
        custom = yaml.safe_load(Path(override).read_text(encoding='utf-8'))
        if not isinstance(custom, dict):
            raise ValueError('Config override must be a YAML mapping')
        for section, values in custom.items():
            if section not in config or not isinstance(values, dict):
                raise ValueError(f'Invalid config section: {section}')
            for key, value in values.items():
                if key not in config[section]:
                    raise ValueError(f'Unknown config parameter: {section}.{key}')
                config[section][key] = value
    return config


def validate(config, scene):
    sim = config['simulation']
    if type(sim['start_running']) is not bool:
        raise ValueError('simulation.start_running must be a boolean')
    for key in ('initial_speed', 'max_speed', 'spawn_interval', 'startup_delay',
                'collection_delay', 'transfer_timeout', 'physics_step', 'real_time_factor',
                'camera_rate'):
        value = sim[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'simulation.{key} must be a positive finite number')
    for key, minimum in (('max_parts', 0), ('camera_width', 64), ('camera_height', 64)):
        if type(sim[key]) is not int or sim[key] < minimum:
            raise ValueError(f'simulation.{key} must be an integer >= {minimum}')
    if not 0.1 <= sim['initial_speed'] <= sim['max_speed'] <= 0.82:
        raise ValueError('Require 0.10 <= initial_speed <= max_speed <= 0.82 m/s')
    if sim['physics_step'] > 0.005:
        raise ValueError('Use a physics step of 0.005 s or smaller for contact stability')
    if not isinstance(sim['sequence'], list) or any(
        not isinstance(color, str) or color not in scene.BINS for color in sim['sequence']
    ):
        raise ValueError('sequence must be a list of red, green, blue, unknown')
    controller = config['controller']
    if not (scene.CAMERA_X < controller['decision_x'] < scene.BRAKE_X
            and math.isfinite(controller['lead_time']) and controller['lead_time'] > 0):
        raise ValueError('Place decision_x between the camera and safety stop, with positive lead_time')


def launch_line(context):
    share = Path(get_package_share_directory('conveyor_bringup'))
    scene_spec = importlib.util.spec_from_file_location('conveyor_scene', share / 'worlds/scene.py')
    scene = importlib.util.module_from_spec(scene_spec)
    scene_spec.loader.exec_module(scene)
    config = load_config(share / 'config/line.yaml', LaunchConfiguration('config').perform(context))
    validate(config, scene)
    gui = flag(context, 'gui')
    headless = flag(context, 'headless_rendering')
    rviz = flag(context, 'rviz')
    gz = shutil.which('gz')
    if not gz:
        raise RuntimeError('Source the ROS 2 Jazzy and Smart Conveyor setup.bash files first')

    directory = tempfile.TemporaryDirectory(prefix='smart-conveyor-')
    world = Path(directory.name) / 'smart_conveyor.sdf'
    world.write_text(scene.make_world(config['simulation']), encoding='utf-8')
    plugin_directory = str(Path(get_package_prefix('conveyor_gazebo')) / 'lib')
    plugin_path = os.pathsep.join(filter(None, [
        plugin_directory, os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
    ]))
    arguments = [gz, 'sim', '-r', '-v', '3', '--force-version', '8']
    if not gui:
        arguments.append('-s')
        if headless:
            arguments.append('--headless-rendering')
    arguments.append(str(world))

    def cleanup(_context):
        directory.cleanup()
        return []

    def stop_after_gazebo(launch_context):
        return [] if launch_context.is_shutdown else [Shutdown(reason='Gazebo exited')]

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        ExecuteProcess(cmd=arguments, name='gazebo', output='screen',
                       additional_env={'GZ_SIM_SYSTEM_PLUGIN_PATH': plugin_path},
                       on_exit=[OpaqueFunction(function=stop_after_gazebo)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='line_bridge',
             parameters=[{'config_file': str(share / 'config/bridge.yaml')}], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_transform',
             arguments=['--x', str(scene.CAMERA_X), '--y', '0', '--z', str(scene.CAMERA_Z),
                        '--qx', '0.7071067812', '--qy', '-0.7071067812', '--qz', '0', '--qw', '0',
                        '--frame-id', 'world', '--child-frame-id', scene.CAMERA_FRAME],
             output='screen'),
        Node(package='conveyor_nodes', executable='perception', output='screen',
             parameters=[config['perception'], {'use_sim_time': True, 'camera_x': scene.CAMERA_X}]),
        Node(package='conveyor_nodes', executable='controller', output='screen',
             parameters=[config['controller'], {'use_sim_time': True, 'release_x': scene.BELT_EDGE}]),
        Node(package='conveyor_nodes', executable='statistics', output='screen',
             parameters=[config['monitor'], {'use_sim_time': True}]),
    ]
    if rviz:
        actions.append(Node(package='rviz2', executable='rviz2', name='line_rviz',
                            arguments=['-d', str(share / 'rviz/line.rviz')],
                            parameters=[{'use_sim_time': True}], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='', description='Optional YAML overrides'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo scene'),
        DeclareLaunchArgument('headless_rendering', default_value='true',
                              description='Use EGL when gui is false'),
        DeclareLaunchArgument('rviz', default_value='false', description='Show RGB and statistics in RViz'),
        OpaqueFunction(function=launch_line),
    ])
