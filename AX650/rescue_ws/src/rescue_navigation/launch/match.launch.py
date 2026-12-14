"""Competition entry point. Only the navigation workspace opens the chassis UART."""
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def launch_match(context):
    share = Path(get_package_share_directory('rescue_navigation'))
    gc = Path(LaunchConfiguration('gc_dir').perform(context))
    vision_config = LaunchConfiguration('vision_config').perform(context)
    polygon = yaml.safe_load(LaunchConfiguration('footprint').perform(context))
    front = max(float(x) for x, y in polygon)
    rear = max(-float(x) for x, y in polygon)
    half = max(abs(float(y)) for x, y in polygon)
    arguments = {k: LaunchConfiguration(k) for k in
                 ('map', 'urdf', 'footprint', 'chassis_port', 'imu_port', 'start_lidar')}
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/bringup.launch.py')),
        launch_arguments={**arguments, 'mode': 'match'}.items())]
    if LaunchConfiguration('start_gc').perform(context) == 'true':
        if LaunchConfiguration('start_camera').perform(context) == 'true':
            camera = yaml.safe_load(Path(vision_config).read_text(encoding='utf-8'))['camera']
            actions.append(Node(package='gc_hik_camera', executable='gc_hik_camera', output='screen',
                                parameters=[{'serial_number': str(camera['serial']),
                                             'exposure_us': float(camera['exposure_us'])}]))
        actions.append(Node(package='gc_robot_control', executable='gc_vision', output='screen',
                            parameters=[{'vision_config': vision_config}]))
    actions.append(Node(package='rescue_navigation', executable='rescue_match', output='screen',
                        parameters=[LaunchConfiguration('match_params'),
                                    {'gc_config': str(gc / 'config/mission.yaml'),
                                     'vision_config': vision_config,
                                     'body_bounds': [front, rear, half]}]))
    return actions


def generate_launch_description():
    root = Path('/root/G/rescue_ws')
    share = Path(get_package_share_directory('rescue_navigation'))
    usb = '/dev/serial/by-path/platform-xhci-hcd.0.auto-usb-0:1.'
    defaults = {
        'map': str(root / 'maps/arena_wall_only.yaml'),
        'urdf': str(root / 'src/car_description/urdf/car.urdf'),
        'footprint': '[[0.154,0.128],[-0.130,0.128],[-0.130,-0.128],[0.154,-0.128]]',
        'match_params': str(share / 'config/match.yaml'),
        'chassis_port': usb + '1:1.0-port0',
        'imu_port': usb + '2:1.0-port0',
        'gc_dir': '/root/GC',
        'vision_config': PathJoinSubstitution([LaunchConfiguration('gc_dir'), 'config', 'vision.yaml']),
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        DeclareLaunchArgument('start_gc', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_lidar', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=launch_match),
    ])
