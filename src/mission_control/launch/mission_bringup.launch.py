"""
mission_bringup.launch.py
=========================

Tum gorev sistemini tek komutla ayaga kaldirir:

  ros2 launch mission_control mission_bringup.launch.py

Baslattigi uretim dugumleri:
  mission_control:  manager, Servo8, P3 guidance/motion adapter, TS recorder
  zed_obstacle_map: filter, map ve obstacle_bridge (BendyRuler beslemesi)
  yolo_jetson:      zed_hsv_node (yalniz HSV; model inference yok)

Argumanlar:
  params_file   : parametre yaml yolu
  use_hsv       : HSV dugumunu baslat (default true)
  use_avoidance : obstacle_bridge dugumunu baslat (default true)
  use_servo8_color : Servo 8 renk alicisini baslat (default true)
  use_parkur3_guidance : Parkur 3 salt-okunur guidance debug (default true)

NOT: ZED wrapper ve MAVROS ayri launch'lardir; onlar zaten calisiyor
varsayilir. Bu launch sadece gorev katmanini baslatir.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mission_control')
    default_params = os.path.join(pkg_share, 'config', 'mission_params.yaml')

    params_file = DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description='Gorev parametre yaml dosyasi'
    )
    use_hsv = DeclareLaunchArgument(
        'use_hsv', default_value='true',
        description='HSV-only hedef tespit dugumunu baslat'
    )
    use_avoidance = DeclareLaunchArgument(
        'use_avoidance', default_value='true',
        description='Cloud filtresi ve obstacle_bridge dugumlerini baslat'
    )
    use_recording = DeclareLaunchArgument(
        'use_recording', default_value='true',
        description='Segmentli Parkur2 map ve Parkur3 HSV video kaydi'
    )
    use_obstacle_map = DeclareLaunchArgument(
        'use_obstacle_map', default_value='true',
        description='OccupancyGrid obstacle map dugumunu baslat'
    )
    use_servo8_color = DeclareLaunchArgument(
        'use_servo8_color', default_value='true',
        description='Salt-okunur Servo 8 renk alicisini baslat'
    )
    use_parkur3_guidance = DeclareLaunchArgument(
        'use_parkur3_guidance', default_value='true',
        description='Parkur 3 guidance debug dugumunu baslat (hareket komutu yok)'
    )

    params = LaunchConfiguration('params_file')

    mission_manager = Node(
        package='mission_control', executable='mission_manager_node',
        name='mission_manager_node', output='screen', parameters=[params],
    )
    servo8_color = Node(
        package='mission_control', executable='servo8_color_receiver_node',
        name='servo8_color_receiver_node', output='screen',
        parameters=[params],
        condition=IfCondition(LaunchConfiguration('use_servo8_color')),
    )
    parkur3_guidance = Node(
        package='mission_control', executable='parkur3_guidance_node',
        name='parkur3_guidance_node', output='screen', parameters=[params],
        condition=IfCondition(LaunchConfiguration('use_parkur3_guidance')),
    )
    parkur3_motion_adapter = Node(
        package='mission_control', executable='parkur3_motion_adapter_node',
        name='parkur3_motion_adapter_node', output='screen',
        parameters=[params],
    )
    parkur3_fcu_feedback = Node(
        package='mission_control', executable='parkur3_fcu_feedback_node',
        name='parkur3_fcu_feedback_node', output='screen',
        parameters=[params],
    )
    parkur3_readiness = Node(
        package='mission_control', executable='parkur3_readiness_node',
        name='parkur3_readiness_node', output='screen', parameters=[params],
    )
    ardurover_ekf_adapter = Node(
        package='ardurover_ekf_adapter',
        executable='ardurover_ekf_adapter_node',
        name='ardurover_ekf_adapter_node', output='screen',
        parameters=[params],
    )
    pointcloud_filter = Node(
        package='zed_obstacle_map', executable='pointcloud_filter_node',
        name='pointcloud_filter_node', output='screen', parameters=[params],
        condition=IfCondition(LaunchConfiguration('use_avoidance')),
    )
    obstacle_bridge = Node(
        package='zed_obstacle_map', executable='obstacle_bridge_node',
        name='obstacle_bridge_node', output='screen', parameters=[params],
        condition=IfCondition(LaunchConfiguration('use_avoidance')),
    )
    hsv_detector = Node(
        package='yolo_jetson', executable='zed_hsv_node',
        name='zed_hsv_node', output='screen', parameters=[params],
        condition=IfCondition(LaunchConfiguration('use_hsv')),
    )

    # Bounded worker queues ile iki onboard MP4 yarış kaydı.
    video_recorder = Node(
        package='mission_control', executable='video_recorder_node',
        name='video_recorder_node', output='screen', parameters=[params],
        condition=IfCondition(LaunchConfiguration('use_recording')),
    )
    obstacle_map = Node(       # Parkur2 recorder kaynagi (OccupancyGrid)
        package='zed_obstacle_map', executable='obstacle_map_node',
        name='obstacle_map_node', output='screen', parameters=[params],
        condition=IfCondition(LaunchConfiguration('use_obstacle_map')),
    )

    return LaunchDescription([
        params_file, use_hsv, use_avoidance, use_recording, use_obstacle_map,
        use_servo8_color,
        use_parkur3_guidance,
        mission_manager, servo8_color, parkur3_guidance,
        parkur3_motion_adapter,
        parkur3_fcu_feedback,
        ardurover_ekf_adapter,
        parkur3_readiness,
        pointcloud_filter, obstacle_bridge, hsv_detector,
        video_recorder, obstacle_map,
    ])
