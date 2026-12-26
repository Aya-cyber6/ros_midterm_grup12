"""Shared infrastructure and mutually exclusive publishers of map -> odom."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .validation import validate_map


def make_launch(mode):
    root = Path(share('grup12_final'))
    args = [DeclareLaunchArgument(x, default_value='true', choices=['true', 'false'])
            for x in ('gui', 'rviz')]
    if mode == 'navigation':
        args.append(DeclareLaunchArgument('map', default_value=str(root / 'maps/campus.yaml')))
    return LaunchDescription(args + [OpaqueFunction(function=start, args=[root, mode])])


def start(context, root, mode):
    def value(arg):
        return LaunchConfiguration(arg).perform(context)

    def node(package, executable, name, params=None, extra=None, **kwargs):
        config = [str(params)] if params else []
        config += [{'use_sim_time': True, **(extra or {})}]
        return Node(package=package, executable=executable, name=name, parameters=config,
                    output='screen', **kwargs)

    cmd = ['gz', 'sim', '-r', '-v', '2']
    if value('gui') == 'false':
        cmd.append('-s')
    cmd.append(str(root / 'worlds/campus.sdf'))
    actions = [ExecuteProcess(cmd=cmd, output='screen', on_exit=Shutdown(reason='Gazebo exited')),
               node('robot_state_publisher', 'robot_state_publisher', 'robot_state_publisher',
                    extra={'robot_description': ParameterValue(
                        (root / 'models/robot.urdf').read_text(), value_type=str)}),
               node('ros_gz_bridge', 'parameter_bridge', 'bridge',
                    extra={'config_file': str(root / 'config/bridge.yaml')})]
    if mode == 'mapping':
        source = Path(share('slam_toolbox')) / 'launch/online_async_launch.py'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(source)),
            launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                              'slam_params_file': str(root / 'config/slam.yaml')}.items()))
    else:
        mapfile = Path(value('map')).expanduser().resolve()
        validate_map(mapfile)
        params = root / 'config/nav2.yaml'
        servers = [
            ('nav2_map_server', 'map_server'), ('nav2_amcl', 'amcl'),
            ('nav2_planner', 'planner_server'), ('nav2_controller', 'controller_server'),
            ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator')]
        for package, name in servers:
            extra = {'yaml_filename': str(mapfile)} if name == 'map_server' else {}
            actions.append(node(package, name, name, params, extra))
        actions.append(node('nav2_lifecycle_manager', 'lifecycle_manager', 'manager',
                            extra={'autostart': True, 'bond_timeout': 12.0,
                                   'node_names': [name for _, name in servers]}))
    if value('rviz') == 'true':
        actions.append(node('rviz2', 'rviz2', 'rviz2',
                            arguments=['-d', str(root / 'rviz' / (mode + '.rviz'))]))
    return actions
