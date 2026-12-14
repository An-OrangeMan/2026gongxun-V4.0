from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


ARENA_LAYERS = {
    'map_topic': '/arena/navigation_map',
    'local_costmap.local_costmap.ros__parameters.static_layer.enabled': 'true',
}


def launch_robot(context):
    mode = LaunchConfiguration('mode').perform(context)
    urdf = LaunchConfiguration('urdf').perform(context)
    map_path = LaunchConfiguration('map').perform(context)
    imu_port = LaunchConfiguration('imu_port').perform(context)
    chassis_port = LaunchConfiguration('chassis_port').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    clock = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}
    actions = []
    match = mode == 'match'
    if match and (not chassis_port or not imu_port):
        raise RuntimeError('Match requires chassis_port and imu_port')

    if chassis_port and imu_port and Path(chassis_port).resolve() == Path(imu_port).resolve():
        raise RuntimeError('chassis_port and imu_port must use different serial devices')

    if urdf:
        description = Path(urdf).expanduser().read_text(encoding='utf-8')
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[clock, {'robot_description': ParameterValue(description, value_type=str)}],
            output='screen',
        ))

    if LaunchConfiguration('start_lidar').perform(context) == 'true':
        driver_launch = Path(get_package_share_directory('lslidar_driver')) / 'launch'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver_launch / 'lsn10p_launch.py')),
        ))

    odom_parameters = [clock]
    if imu_port:
        actions.append(Node(
            package='rescue_navigation', executable='jy901p_imu',
            parameters=[clock, {'port': imu_port}], output='screen', respawn=True, respawn_delay=2.0,
        ))
        odom_parameters.append({'imu_topic': 'imu/data_raw'})

    if LaunchConfiguration('odom_source').perform(context) == 'laser':
        actions.append(Node(
            package='rescue_navigation', executable='laser_odometry',
            parameters=odom_parameters, output='screen',
        ))

    arena_start_pose = mode in ('navigation', 'match') and Path(map_path).name in {
        'arena_with_safety_zones.yaml', 'arena_wall_only.yaml',
    }
    if chassis_port:
        actions.append(Node(
            package='rescue_navigation', executable='chassis_serial',
            parameters=[clock, {'port': chassis_port, 'arena_start_pose': arena_start_pose, 'match': match}],
            remappings=[('cmd_vel', 'mission/cmd_vel')] if match else [],
            output='screen',
        ))

    if mode == 'mapping':
        slam_launch = Path(get_package_share_directory('slam_toolbox')) / 'launch'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam_launch / 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': LaunchConfiguration('slam_params_file'),
            }.items(),
        ))

    if mode in ('navigation', 'match'):
        footprint = LaunchConfiguration('footprint').perform(context)
        if not map_path or not footprint:
            raise RuntimeError('Navigation requires map:=<map.yaml> and footprint:=<measured polygon>')

        if match and not arena_start_pose:
            raise RuntimeError('Match requires the arena map')
        nav2_launch = Path(get_package_share_directory('nav2_bringup')) / 'launch'
        rewrites = {'footprint': footprint}
        if arena_start_pose:
            # Both static layers consume the filled map. AMCL stays on /map.
            actions.append(Node(package='rescue_navigation', executable='arena_map',
                                parameters=[clock], output='screen'))
            rewrites.update(ARENA_LAYERS)
        params = RewrittenYaml(
            source_file=LaunchConfiguration('nav2_params_file'),
            param_rewrites=rewrites,
            convert_types=True,
        )
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_launch / 'bringup_launch.py')),
            launch_arguments={
                'slam': 'False',
                'map': str(Path(map_path).expanduser().resolve()),
                'use_sim_time': use_sim_time,
                'params_file': params,
                'autostart': 'True',
                'use_composition': 'False',
            }.items(),
        ))

    return actions


def generate_launch_description():
    config = Path(get_package_share_directory('rescue_navigation')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='robot', choices=['robot', 'mapping', 'navigation', 'match']),
        DeclareLaunchArgument('urdf', default_value='', description='URDF file for the sensor TFs'),
        DeclareLaunchArgument('start_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('imu_port', default_value='', description='Serial device for the JY901P'),
        DeclareLaunchArgument('chassis_port', default_value='', description='STM32 serial device at 115200 8N1'),
        DeclareLaunchArgument('odom_source', default_value='laser', choices=['laser', 'external']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('slam_params_file', default_value=str(config / 'slam.yaml')),
        DeclareLaunchArgument('nav2_params_file', default_value=str(config / 'nav2.yaml')),
        DeclareLaunchArgument('map', default_value='', description='Occupancy map YAML for navigation'),
        DeclareLaunchArgument('footprint', default_value='', description='Measured [[x, y], ...] in meters'),
        OpaqueFunction(function=launch_robot),
    ])
