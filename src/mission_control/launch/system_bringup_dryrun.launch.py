"""Safe full-system dry-run wrapper; all vehicle-write gates stay closed."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Reuse production bringup with an immutable safe parameter profile."""
    share = get_package_share_directory('mission_control')
    system_launch = os.path.join(
        share, 'launch', 'system_bringup.launch.py')
    dryrun_params = os.path.join(
        share, 'config', 'mission_params_dryrun.yaml')

    use_zed = DeclareLaunchArgument('use_zed', default_value='true')
    use_mavros = DeclareLaunchArgument('use_mavros', default_value='true')
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(system_launch),
        launch_arguments={
            'params_file': dryrun_params,
            'use_zed': LaunchConfiguration('use_zed'),
            'use_mavros': LaunchConfiguration('use_mavros'),
            # These are intentionally constants, not user-overridable motion
            # gates. FCU URL, ZED serial/model and camera profile remain the
            # production system_bringup defaults.
            'use_hsv': 'true',
            'use_avoidance': 'true',
            'use_recording': 'false',
            'use_obstacle_map': 'true',
            'use_servo8_color': 'true',
            'use_parkur3_guidance': 'true',
        }.items())
    return LaunchDescription([use_zed, use_mavros, include])
