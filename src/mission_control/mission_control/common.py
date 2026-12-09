"""
Tum gorev dugumlerinin paylastigi sabitler ve QoS profilleri.

Neden tek dosya?  ROS2'de topic ismi derleme aninda dogrulanmaz. Bir yerde
'/mission/state', baska yerde 'mission/state' yazarsan iki AYRI topic olusur
ve hicbir hata almadan veri akmaz (ros2-robotics skill: topic-name-typo).
Isimleri tek yerde tutup her yerde buradan import ederek bu sinifi engelliyoruz.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)


def run_ros_node(node_factory, args=None):
    """Spin one node and make SIGINT/already-shutdown cleanup idempotent."""
    rclpy.init(args=args)
    node = None
    try:
        node = node_factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            # Humble's try_shutdown() is explicitly idempotent. The signal
            # handler may already have invalidated the default context.
            rclpy.try_shutdown()


# ---------------------------------------------------------------------------
# TOPIC ISIMLERI
# ---------------------------------------------------------------------------
class Topics:
    # Gorev yonetimi
    MISSION_STATE = '/mission/state'
    EMERGENCY = '/mission/emergency'          # std_msgs/Bool  (kill switch)

    # Algilama (mevcut dugumler)
    ZED_CLOUD = '/zed/zed_node/point_cloud/cloud_registered'
    FILTERED_OBSTACLE_CLOUD = '/perception/filtered_obstacle_cloud'
    ZED_IMAGE = '/zed/zed_node/rgb/color/rect/image'
    ZED_CAMERA_INFO = '/zed/zed_node/rgb/color/rect/camera_info'
    SERVO8_STATUS = '/servo8/status'
    OBSTACLE_SEND = '/mavros/obstacle/send'   # BendyRuler beslemesi (LaserScan)
    OBSTACLE_GRID = '/zed_obstacle_map/grid'  # OccupancyGrid (Dosya 3 kaynagi)
    AVOID_SECTORS = '/obstacle_avoidance/sectors'
    AVOID_DECISION = '/obstacle_avoidance/decision'

    # YOLO / kamikaze
    HSV_DETECTIONS = '/hsv/detections'
    HSV_ANNOTATED = '/hsv/annotated_image'
    # Compatibility aliases for non-production legacy nodes only.
    YOLO_DETECTIONS = HSV_DETECTIONS
    YOLO_ANNOTATED = HSV_ANNOTATED
    IHA_TARGET_COLOR = '/iha/target_color'
    KAMIKAZE_STATUS = '/kamikaze/status'
    PARKUR3_GUIDANCE_STATUS = '/parkur3/guidance_status'
    PARKUR3_MOTION_STATUS = '/parkur3/motion_status'

    # MAVROS
    MAVROS_STATE = '/mavros/state'
    MAVROS_WP_REACHED = '/mavros/mission/reached'
    MAVROS_GLOBAL_POS = '/mavros/global_position/global'
    MAVROS_SETPOINT_VEL = '/mavros/setpoint_velocity/cmd_vel_unstamped'
    MAVROS_SETPOINT_GLOBAL = '/mavros/setpoint_position/global'  # GUIDED hedef (P2)
    MAVROS_WAYPOINTS = '/mavros/mission/waypoints'  # yuklu gorev (WP5 konumu icin)
    MAVROS_STATUSTEXT = '/mavros/statustext/recv'   # IHA renk (MAVLink STATUSTEXT)


# ---------------------------------------------------------------------------
# SERVIS ISIMLERI
# ---------------------------------------------------------------------------
class Services:
    SET_TARGET_COLOR = '/mission/set_target_color'
    SET_PARKUR = '/mission/set_parkur'            # sadece test/debug
    EMERGENCY_STOP = '/mission/emergency_stop'     # std_srvs/Trigger

    OBSTACLE_BRIDGE_ENABLE = '/obstacle_bridge/enable'   # std_srvs/SetBool
    KAMIKAZE_ENABLE = '/kamikaze/enable'                 # std_srvs/SetBool


# ---------------------------------------------------------------------------
# QoS PROFILLERI  (ros2-robotics skill: qos-mismatch = sessiz baglanti hatasi)
# ---------------------------------------------------------------------------

# Sensor verisi: ZED gibi kaynaklar BEST_EFFORT yayinlar. Aboneligi de
# BEST_EFFORT yapmazsan HICBIR veri gelmez ama hata da almazsin.
SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
    durability=QoSDurabilityPolicy.VOLATILE,
)

# Komut/karar verisi: mutlaka ulassin.
COMMAND_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.VOLATILE,
)

# Durum/latch: gec baglanan dugum de son degeri alsin (mission state gibi).
STATE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)
