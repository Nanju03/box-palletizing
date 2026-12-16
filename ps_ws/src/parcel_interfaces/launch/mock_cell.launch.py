"""Launch isolated ROS 2 processes for a single mock parcel."""

from os import getenv

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    RegisterEventHandler,
    SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def finish(event, _context):
    if event.returncode:
        raise RuntimeError(f'mock cell stopped with coordinator exit code {event.returncode}')
    return [EmitEvent(event=Shutdown(reason='mock cell coordinator finished'))]


def generate_launch_description():
    distro = getenv('ROS_DISTRO')
    if distro == 'humble':
        discovery = [
            UnsetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE'),
            SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        ]
    elif distro == 'jazzy':
        discovery = [
            UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
            SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        ]
    else:
        raise RuntimeError('Source the Humble or Jazzy ROS 2 environment before launching')

    nero = Node(
        package='parcel_interfaces',
        executable='nero_feed',
        parameters=[{'scenario': LaunchConfiguration('nero_scenario')}],
        output='screen',
    )
    mio = Node(
        package='parcel_interfaces',
        executable='mock_mio',
        parameters=[
            {'verification_pending': ParameterValue(LaunchConfiguration('verification_pending'), value_type=bool)},
        ],
        output='screen',
    )
    main = Node(package='parcel_interfaces', executable='cell_coordinator', output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('nero_scenario', default_value='normal'),
        DeclareLaunchArgument('verification_pending', default_value='false'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '48'),
        *discovery,
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable('SKIP_DEFAULT_XML', '1'),
        *[
            UnsetEnvironmentVariable(name) for name in (
                'ROS_DISCOVERY_SERVER',
                'ROS_STATIC_PEERS',
                'FASTDDS_DEFAULT_PROFILES_FILE',
                'FASTRTPS_DEFAULT_PROFILES_FILE',
            )
        ],
        RegisterEventHandler(OnProcessExit(target_action=main, on_exit=finish)),
        nero,
        mio,
        main,
    ])
