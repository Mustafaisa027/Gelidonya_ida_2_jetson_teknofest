"""
system_bringup.launch.py  —  TAM SİSTEM (Jetson Orin Nano'ya güç verince her şey)
=============================================================================

Tek komutla İDA'nın tüm otonomi yığınını ayağa kaldırır:
  1. ZED2i sürücüsü (zed_wrapper)
  2. MAVROS (CUAV X7+ ↔ ROS2 köprüsü)
  3. TEKNOFEST görev düğümleri (mission_bringup: manager, Servo8, HSV,
     Parkur2 perception, Parkur3 guidance/motion diagnostics, recording)

Kullanım:
  ros2 launch mission_control system_bringup.launch.py

Tek boot owner: deploy/gelidonya-mission.service (systemd).

Argümanlar:
  fcu_url       : MAVROS'un CUAV X7+'a bağlantısı (varsayilan USB)
  use_zed       : ZED2i sürücüsünü başlat (default true)
  use_mavros    : MAVROS'u başlat (default true)
  params_file   : görev parametre yaml'ı
  mission_delay : ZED/MAVROS otursun diye görev düğümlerini geciktirme (s)

NOT: ZED wrapper ve MAVROS harici paketlerdir; launch dosyası isimleri/argümanları
kurulu sürüme göre değişebilir. Aşağıdaki include'lar zed-ros2-wrapper ve
mavros ROS2 (Humble) varsayar. Farklıysa ilgili bloğu düzenle ya da o bileşeni
use_zed:=false / use_mavros:=false ile kapatıp ayrı başlat.
"""

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
    TimerAction,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Yaris gunu dogru profilin yuklenmesi tek bir arguman/ortam degiskenine
# baglidir. systemd bunu profile:=${MISSION_PROFILE} ile gecer.
# Burada yalniz uretim profilleri vardir. Teshis/dogrulama profilleri kendi
# wrapper launch'lari uzerinden params_file'i acikca gecerek gelir.
PROFILES = {
    'workshop': 'mission_params.yaml',              # guvenli varsayilan
    'race': 'mission_params_race_authorized.yaml',  # P2->P3 otonom gecis acik
}


def _authority_summary(params_path):
    """Profilin gercek yetki bayraklarini yaml'dan oku (asla degistirme)."""
    try:
        with open(params_path, encoding='utf-8') as handle:
            params = yaml.safe_load(handle) or {}
    except (OSError, yaml.YAMLError) as exc:
        return f'params okunamadi: {exc}'
    manager = params.get('mission_manager_node', {}).get('ros__parameters', {})
    adapter = params.get(
        'parkur3_motion_adapter_node', {}).get('ros__parameters', {})
    return (
        f"manage_flight_mode={manager.get('manage_flight_mode')} "
        f"p2_send_guided_target={manager.get('p2_send_guided_target')} "
        f"enable_setpoint_publish={manager.get('enable_setpoint_publish')} "
        f"p3_motion={adapter.get('enable_motion')}/"
        f"{adapter.get('command_allowed')}")


def _select_profile(context, *_args, **_kwargs):
    """Profil adini params dosyasina cevir ve boot logunda acikca ilan et."""
    explicit = LaunchConfiguration('params_file').perform(context).strip()
    profile = LaunchConfiguration('profile').perform(context).strip().lower()
    if explicit:
        return [
            LogInfo(msg=f'GOREV PROFILI: params_file elle verildi -> {explicit}'),
            LogInfo(msg=f'GOREV PROFILI yetkileri: {_authority_summary(explicit)}'),
        ]
    if profile not in PROFILES:
        raise RuntimeError(
            f'Bilinmeyen profile:={profile}. Gecerli degerler: '
            + ', '.join(sorted(PROFILES)))
    path = os.path.join(
        get_package_share_directory('mission_control'), 'config',
        PROFILES[profile])
    return [
        SetLaunchConfiguration('params_file', path),
        LogInfo(msg=f'GOREV PROFILI: {profile} -> {path}'),
        LogInfo(msg=f'GOREV PROFILI yetkileri: {_authority_summary(path)}'),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('mission_control')
    default_params = os.path.join(pkg_share, 'config', 'mission_params.yaml')

    # ------------------------------------------------------------------
    # Argümanlar
    # ------------------------------------------------------------------
    args = [
        DeclareLaunchArgument(
            'fcu_url',
            # Jetson CUAV X7+ TELEM2 (SERIAL2, 921600) portuna bağlı.
            # Cihaz adı bağlantı şekline göre değişir:
            #   USB-TTL adaptör      -> /dev/ttyUSB0
            #   Jetson 40-pin UART   -> /dev/ttyTHS1
            #   FC'nin USB portu     -> /dev/ttyACM0  (TELEM2 değil, SERIAL0)
            # Doğrula: ls -l /dev/ttyUSB* /dev/ttyTHS* /dev/serial/by-id/
            default_value='serial:///dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0:115200',
            description='MAVROS FCU bağlantısı (CUAV X7+)'
        ),
        DeclareLaunchArgument('use_zed', default_value='true'),
        DeclareLaunchArgument(
            'zed_serial_number', default_value='77369279',
            description='ZED2i kamera seri numarasi'
        ),
        DeclareLaunchArgument(
            'zed_param_overrides',
            default_value=(
                'general.grab_resolution:=HD720;'
                'general.grab_frame_rate:=30;'
                'general.pub_frame_rate:=15.0;'
                'depth.depth_mode:=NEURAL_LIGHT;'
                'depth.depth_stabilization:=0;'
                'depth.publish_depth_map:=true;'
                'depth.publish_point_cloud:=true;'
                'depth.point_cloud_freq:=5.0;'
                'pos_tracking.pos_tracking_enabled:=false;'
                'pos_tracking.publish_tf:=false;'
                'pos_tracking.publish_map_tf:=false;'
                'mapping.mapping_enabled:=false;'
                'object_detection.od_enabled:=false;'
                'body_tracking.bt_enabled:=false'
            ),
            description='ZED2i kararlilik icin dusuk-yuk parametreleri'
        ),
        DeclareLaunchArgument('use_mavros', default_value='true'),
        DeclareLaunchArgument('use_hsv', default_value='true'),
        DeclareLaunchArgument('use_avoidance', default_value='true'),
        DeclareLaunchArgument('use_recording', default_value='true'),
        DeclareLaunchArgument('use_obstacle_map', default_value='true'),
        DeclareLaunchArgument('use_servo8_color', default_value='true'),
        DeclareLaunchArgument('use_parkur3_guidance', default_value='true'),
        DeclareLaunchArgument(
            'profile', default_value='workshop',
            description='workshop (guvenli varsayilan) | race (yaris)'
        ),
        # Bos birakilirsa profile'dan cozulur; elle verilirse o kazanir.
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument(
            'mission_delay', default_value='6.0',
            description='ZED/MAVROS otursun diye görev düğümü gecikmesi (s)'
        ),
    ]

    params = LaunchConfiguration('params_file')

    # ------------------------------------------------------------------
    # 1) ZED2i sürücüsü
    # ------------------------------------------------------------------
    zed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('zed_wrapper'), 'launch', 'zed_camera.launch.py'
            ])
        ]),
        launch_arguments={
            'camera_model': 'zed2i',
            'serial_number': LaunchConfiguration('zed_serial_number'),
            'publish_tf': 'false',
            'publish_map_tf': 'false',
            'param_overrides': LaunchConfiguration('zed_param_overrides'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_zed')),
    )
    zed_profile_check = LogInfo(msg=(
        'ZED Parkur-3 profile: depth_stabilization=0, pos_tracking=false, '
        'publish_tf=false, publish_map_tf=false. Runtime ZED logunda '
        '"Starting Positional Tracking" gorulmemelidir.'))

    # ------------------------------------------------------------------
    # 2) MAVROS (CUAV X7+ / ArduPilot köprüsü)
    #    Node olarak çalıştırılıyor; plugin allowlist gerekiyorsa mavros
    #    apm_pluginlists.yaml / apm_config.yaml parametre olarak eklenebilir.
    # ------------------------------------------------------------------
    # DIKKAT: mavros_node bir CONTAINER'dir; icinde 'mavros_router' ve 'mavros'
    # (UAS) dugumlerini kendisi olusturur. Disaridan name= / namespace= vermek
    # bu isimlendirmeyi bozar ve dugum hic ayaga kalkmaz (topic'ler gorunur
    # ama yayinci yoktur -> 'ros2 topic echo' sonsuz bekler). Varsayilanlari
    # birak: topic'ler zaten /mavros/... altinda olusur.
    mavros = Node(
        package='mavros', executable='mavros_node', output='screen',
        parameters=[{
            'fcu_url': LaunchConfiguration('fcu_url'),
            'gcs_url': '',
            'tgt_system': 1,
            'tgt_component': 1,
            'fcu_protocol': 'v2.0',
            # ArduPilot proximity verisini DISTANCE_SENSOR olarak geri yayinliyor;
            # kullanmiyoruz ve plugin saniyede 3 hata basip gercek hatalari
            # gizliyor ('DS: no mapping for sensor id'). Kapat.
            'plugin_denylist': ['distance_sensor'],
        }],
        condition=IfCondition(LaunchConfiguration('use_mavros')),
    )

    # ------------------------------------------------------------------
    # 3) Görev düğümleri — ZED/MAVROS otursun diye gecikmeli başlat
    # ------------------------------------------------------------------
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('mission_control'),
                'launch', 'mission_bringup.launch.py'
            ])
        ]),
        launch_arguments={
            'params_file': params,
            'use_hsv': LaunchConfiguration('use_hsv'),
            'use_avoidance': LaunchConfiguration('use_avoidance'),
            'use_recording': LaunchConfiguration('use_recording'),
            'use_obstacle_map': LaunchConfiguration('use_obstacle_map'),
            'use_servo8_color': LaunchConfiguration('use_servo8_color'),
            'use_parkur3_guidance': LaunchConfiguration(
                'use_parkur3_guidance'),
        }.items(),
    )
    mission_delayed = TimerAction(
        period=LaunchConfiguration('mission_delay'),
        actions=[LogInfo(msg='Gorev dugumleri baslatiliyor...'), mission],
    )

    return LaunchDescription(
        args + [OpaqueFunction(function=_select_profile),
                zed_profile_check, zed, mavros, mission_delayed])
