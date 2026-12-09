#!/usr/bin/env python3
"""
mission_manager_node
=====================

Gorevin BEYNI. 3 parkuru tek seferde, operator girisi olmadan otomatik
yoneten durum makinesi (sartname 5.5.2.2: "Parkurlar arasi gecis kullanici
girisi olmadan otomatik olarak algilanacak ve yapilacaktir").

AKIS
----
  BOOT      : MAVROS baglantisi + GPS + sensor bekle
  READY     : gorev yuklu, hedef renk atanmis, START (arm+AUTO) bekle
  PARKUR1   : AUTO. WP1..WP4 nokta takip. Engel kacinma KAPALI.
              -> WP4'e (parkur1_last_wp) ulasilinca PARKUR2
  PARKUR2   : GUIDED. Jetson WP5'i hedef olarak yayinlar; ZED->obstacle_bridge
              CUAV X7+'daki BendyRuler'i besler ve manevrayi ArduPilot yapar.
              Arac 0.30-3.00 m araligindaki engellerden kacar.
              -> WP5'e varilinca (mesafe esigi) PARKUR3
  PARKUR3_PRECHECK -> SEARCH -> ALIGN -> ATTACK -> REACQUIRE (gerektiginde)
  -> TERMINAL_ATTACK -> IMPACT_CONFIRMED -> DONE_HOLD.
  Parkur-3 hedefi Servo8 ile kilitlenen renkte, HSV-only olarak izlenir.
  DONE_HOLD : tum hareket onerileri sifir; yeni gorev icin explicit reset gerekir.
  EMERGENCY : kill switch; her seyi durdur

Bu dugum motoru DOGRUDAN surmez. Kacinmayi ArduPilot'un gomulu BendyRuler'ina
birakir; sadece hangi alt-sistemin aktif oldugunu kontrol eder ve /mission/state
yayinlar. Diger dugumler bu state'i dinleyip kendini aktif/pasif eder.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup

from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2

from mission_interfaces.msg import (
    MissionState, TargetColor, KamikazeStatus, Servo8ColorStatus,
    Parkur3GuidanceStatus, Parkur3MotionStatus, Parkur3Readiness,
)
from mission_interfaces.srv import SetTargetColor, SetParkur

from .common import Topics, Services, SENSOR_QOS, COMMAND_QOS, STATE_QOS
from .mission_flow_contract import (
    accept_reached_event, coordinate_is_valid, p2_target_authority,
    critical_heartbeat_stale, mode_handshake_status, mode_retry_allowed,
    mission_at_start, mission_start_allowed, p3_done_hold_allowed,
    validate_course_mission,
)

# MAVROS mesajlari (Jetson uzerinde mevcut). Gelistirme makinesinde
# bulunmayabilir; import basarisiz olursa dugum yine calisir, sadece
# MAVROS'a bagli otomatik gecis pasif kalir (test/debug icin SetParkur kullan).
try:
    from mavros_msgs.msg import State as MavrosState
    from mavros_msgs.msg import WaypointReached, WaypointList
    from mavros_msgs.srv import SetMode
    from sensor_msgs.msg import NavSatFix
    from geographic_msgs.msg import GeoPoseStamped
    MAVROS_AVAILABLE = True
except ImportError:  # pragma: no cover
    MavrosState = None
    WaypointReached = None
    WaypointList = None
    SetMode = None
    NavSatFix = None
    GeoPoseStamped = None
    MAVROS_AVAILABLE = False


def haversine_m(lat1, lon1, lat2, lon2):
    """Iki cografi nokta arasi mesafe (metre). GUIDED'de WP5'e varisi olcer."""
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = (math.sin(dp / 2.0) ** 2 +
         math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2)
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


COLOR_NAMES = {
    TargetColor.UNKNOWN: 'unknown',
    TargetColor.RED: 'red',
    TargetColor.GREEN: 'green',
    TargetColor.BLACK: 'black',
}


def mode_request_allowed(manage_flight_mode, mode, operator_override):
    """Pure gate used before any SetMode request state is created."""
    return bool(manage_flight_mode and mode and not operator_override)


def p2_setpoint_allowed(p2_send_target, enable_setpoint_publish):
    """Require both independent Parkur-2 setpoint gates."""
    return bool(p2_send_target and enable_setpoint_publish)


def target_color_update_allowed(locked, color):
    """Accept only supported colors before the physical mission starts."""
    return bool(
        not locked and int(color) in (
            TargetColor.RED, TargetColor.GREEN, TargetColor.BLACK))


def p3_precheck_sensor_required(mission_state):
    """Limit high-rate image deserialization to the Parkur-3 lifecycle."""
    return int(mission_state) in (
        MissionState.STATE_PARKUR3,
        MissionState.STATE_PARKUR3_PRECHECK,
        MissionState.STATE_PARKUR3_GUIDED_READY,
        MissionState.STATE_PARKUR3_TRACKING,
        MissionState.STATE_PARKUR3_TARGET_LOST,
        MissionState.STATE_PARKUR3_SEARCH,
        MissionState.STATE_PARKUR3_ALIGN,
        MissionState.STATE_PARKUR3_ATTACK,
        MissionState.STATE_PARKUR3_REACQUIRE,
        MissionState.STATE_PARKUR3_TERMINAL_ATTACK,
        MissionState.STATE_PARKUR3_IMPACT_CONFIRMED,
    )


class MissionManagerNode(Node):

    def __init__(self):
        super().__init__('mission_manager_node')

        # ------------------------------------------------------------------
        # PARAMETRELER
        # ------------------------------------------------------------------
        # MAVROS wp_seq ArduPilot mission indeksidir (HOME dahil).
        # ArduPilot item 0 = HOME. Gercek noktalar 1'den baslar:
        self.declare_parameter('parkur1_last_wp', 4)   # WP4 (item0=HOME)
        self.declare_parameter('parkur2_last_wp', 5)   # WP5 (item0=HOME)
        self.declare_parameter('require_target_color', True)  # P3 icin renk sart mi
        self.declare_parameter('control_rate_hz', 5.0)
        self.declare_parameter('auto_start_on_auto_mode', True)
        self.declare_parameter('kamikaze_timeout_s', 90.0)
        self.declare_parameter('require_gps_before_start', False)
        self.declare_parameter('require_mission_before_start', False)
        self.declare_parameter('require_companion_nodes_before_start', False)
        self.declare_parameter('enable_avoidance_during_prearm', False)
        self.declare_parameter('enable_debug_set_parkur_service', False)
        self.declare_parameter(
            'required_companion_nodes',
            ['obstacle_bridge_node', 'zed_hsv_node', 'parkur3_guidance_node']
        )

        # Ucus modu yonetimi. Baslangic: operator AUTO+ARM yapar -> gorev baslar.
        # Sonra mission_manager her parkur icin modu kendisi ayarlar:
        #   Parkur-1/2: AUTO  -> ArduPilot yuklu waypoint gorevini izler
        #               (Parkur-2'de gomulu BendyRuler engelden kacar)
        #   Parkur-3:   GUIDED -> hedef bir waypoint degil; Servo8 renk authority
        #               ve HSV guidance onerileri kullanilir. Bu turda motion kapali.
        # EMERGENCY: HOLD (araci durdur)
        self.declare_parameter('parkur1_mode', 'AUTO')
        self.declare_parameter('parkur2_mode', 'GUIDED')
        self.declare_parameter('parkur3_mode', 'GUIDED')
        self.declare_parameter('emergency_mode', 'HOLD')
        self.declare_parameter('manage_flight_mode', False)  # safety: sadece izle
        self.declare_parameter('mode_retry_period_s', 1.0)  # mod dogrulanmazsa tekrar
        # Alt sistem SetBool istegi bu sure icinde yanitlanmazsa birakilip
        # yeniden gonderilir (yanitsiz kalan tek istek zinciri kilitlemesin).
        self.declare_parameter('service_response_timeout_s', 2.0)
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('enable_setpoint_publish', False)
        self.declare_parameter('p2_finish_confirm_s', 2.0)
        self.declare_parameter('safe_pause_s', 3.0)
        self.declare_parameter('hold_confirm_timeout_s', 5.0)
        self.declare_parameter('mode_command_max_retries', 3)
        self.declare_parameter('mode_command_timeout_s', 1.0)
        self.declare_parameter('mode_transition_grace_s', 2.0)
        self.declare_parameter('servo8_timeout_s', 1.0)
        self.declare_parameter('yolo_timeout_s', 0.5)
        self.declare_parameter('zed_timeout_s', 1.0)
        self.declare_parameter('p2_obstacle_timeout_s', 0.75)
        self.declare_parameter('p2_obstacle_output_timeout_s', 0.50)
        self.declare_parameter('p2_obstacle_clear_wait_s', 1.5)
        self.declare_parameter('p3_readiness_timeout_s', 0.75)

        # Parkur-2 GUIDED navigasyonu:
        # Jetson WP5'i hedef olarak surekli gonderir; CUAV X7+ uzerindeki
        # BendyRuler (OA_TYPE=1) bu hedefe giderken ZED'den beslenen engellerden
        # kacar. Yani manevra/motor kontrolu ArduPilot'ta kalir, biz sadece
        # "nereye gidilecek" bilgisini veririz.
        self.declare_parameter('p2_send_guided_target', False)
        self.declare_parameter('p2_arrival_radius_m', 2.5)   # WP5'e varis yaricapi
        self.declare_parameter('p2_target_alt', 0.0)         # deniz araci: 0

        self.parkur1_last_wp = int(self.get_parameter('parkur1_last_wp').value)
        self.parkur2_last_wp = int(self.get_parameter('parkur2_last_wp').value)
        self.require_target_color = bool(self.get_parameter('require_target_color').value)
        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.auto_start = bool(self.get_parameter('auto_start_on_auto_mode').value)
        self.kamikaze_timeout_s = float(self.get_parameter('kamikaze_timeout_s').value)
        self.require_gps = bool(
            self.get_parameter('require_gps_before_start').value)
        self.require_mission = bool(
            self.get_parameter('require_mission_before_start').value)
        self.require_companion_nodes = bool(
            self.get_parameter('require_companion_nodes_before_start').value)
        self.enable_avoidance_during_prearm = bool(
            self.get_parameter('enable_avoidance_during_prearm').value)
        self.enable_debug_set_parkur_service = bool(
            self.get_parameter('enable_debug_set_parkur_service').value)
        self.required_companion_nodes = [
            str(name).lstrip('/')
            for name in self.get_parameter('required_companion_nodes').value
        ]

        self.parkur1_mode = str(self.get_parameter('parkur1_mode').value)
        self.parkur2_mode = str(self.get_parameter('parkur2_mode').value)
        self.parkur3_mode = str(self.get_parameter('parkur3_mode').value)
        self.emergency_mode = str(self.get_parameter('emergency_mode').value)
        self.manage_flight_mode = bool(self.get_parameter('manage_flight_mode').value)
        self.mode_retry_period = float(self.get_parameter('mode_retry_period_s').value)
        self.service_response_timeout_s = max(0.5, float(
            self.get_parameter('service_response_timeout_s').value))
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.enable_setpoint_publish = bool(
            self.get_parameter('enable_setpoint_publish').value)
        self.p2_finish_confirm_s = float(self.get_parameter('p2_finish_confirm_s').value)
        self.safe_pause_s = float(self.get_parameter('safe_pause_s').value)
        self.hold_confirm_timeout_s = float(
            self.get_parameter('hold_confirm_timeout_s').value)
        self.mode_command_max_retries = int(
            self.get_parameter('mode_command_max_retries').value)
        self.mode_command_timeout_s = float(
            self.get_parameter('mode_command_timeout_s').value)
        self.mode_transition_grace_s = float(
            self.get_parameter('mode_transition_grace_s').value)
        self.servo8_timeout_s = float(self.get_parameter('servo8_timeout_s').value)
        self.yolo_timeout_s = float(self.get_parameter('yolo_timeout_s').value)
        self.zed_timeout_s = float(self.get_parameter('zed_timeout_s').value)
        self.p2_obstacle_timeout_s = float(
            self.get_parameter('p2_obstacle_timeout_s').value)
        self.p2_obstacle_output_timeout_s = float(
            self.get_parameter('p2_obstacle_output_timeout_s').value)
        self.p2_obstacle_clear_wait_s = float(
            self.get_parameter('p2_obstacle_clear_wait_s').value)
        self.p3_readiness_timeout_s = float(
            self.get_parameter('p3_readiness_timeout_s').value)

        self.p2_send_target = bool(self.get_parameter('p2_send_guided_target').value)
        self.p2_arrival_radius = float(self.get_parameter('p2_arrival_radius_m').value)
        self.p2_target_alt = float(self.get_parameter('p2_target_alt').value)

        # ------------------------------------------------------------------
        # DURUM DEGISKENLERI
        # ------------------------------------------------------------------
        self.state = MissionState.STATE_BOOT
        self.parkur = 0
        self.last_reached_wp = -1
        self.current_wp = 0

        self.mavros_connected = False
        self.armed = False
        self.flight_mode = ''

        self.target_color = TargetColor.UNKNOWN
        self.target_color_locked = False   # gorev basladiktan sonra kilitlenir

        self.kamikaze_engaged = False
        self.kamikaze_phase = 0
        self.parkur3_enter_time = None

        self.emergency = False
        self.operator_override = False
        self.motion_allowed = False
        self.precheck_passed = False
        self.transition_reason = 'boot'
        self.p2_finish_candidate_time = None
        self.safe_pause_start_time = None
        self.last_gps_time = None
        self.last_servo8_time = None
        self.servo8_valid = False
        self.last_yolo_time = None
        self.last_zed_time = None
        self.last_camera_info_time = None
        self.precheck_detail = 'PRECHECK henuz calismadi'
        self.p3_guidance_state = ''
        self.p3_abort_reason = ''

        # Parkur-2 GUIDED navigasyonu icin konum bilgisi
        self.wp_targets = {}        # {seq: (lat, lon)} — yuklu gorevden
        self.current_lat = None
        self.current_lon = None
        self.gps_valid = False
        self.dist_to_wp5 = None
        self.last_mission_time = None
        self.mission_valid = False
        self.mission_detail = 'mission_not_received'
        self.mission_current_seq = -1
        self.mission_at_start = False
        self.reached_seqs = set()
        self.last_p2_obstacle_time = None
        self.last_p2_target_publish_time = None
        self.p2_target_authority_ready = False
        self.p2_blocking_reason = 'wrong_state'
        self.p2_finish_candidate = False
        self.p2_finish_confirmed = False
        self.p2_target_issued = False
        self.p2_obstacle_authority_start = None
        self.last_p2_obstacle_output_time = None
        self.p2_critical_fault = False
        self.last_p3_readiness_time = None
        self.p3_readiness_bench_ready = False
        self.p3_readiness_field_ready = False
        self.p3_readiness_mode_valid = False
        self.p3_guided_handshake_started = False
        self.last_p3_motion_status_time = None
        self.p3_motion_unblocked = False
        self.p3_motion_enable_requested = False
        self.p3_motion_command_allowed = False
        self.p3_critical_fault = False

        # Callback gruplari: agir/uzun servis cagrilari kontrol dongusunu
        # bloklamasin (ros2-robotics skill: blocking-callback).
        self.cb_sensors = MutuallyExclusiveCallbackGroup()
        self.cb_clients = ReentrantCallbackGroup()

        # ------------------------------------------------------------------
        # PUBLISHER
        # ------------------------------------------------------------------
        self.state_pub = self.create_publisher(
            MissionState, Topics.MISSION_STATE, STATE_QOS
        )

        # Parkur-2 GUIDED hedefi (WP5). ArduPilot bu hedefe giderken
        # BendyRuler ile engellerden kacar.
        self.guided_target_pub = None
        if MAVROS_AVAILABLE:
            self.guided_target_pub = self.create_publisher(
                GeoPoseStamped, Topics.MAVROS_SETPOINT_GLOBAL, COMMAND_QOS
            )

        # ------------------------------------------------------------------
        # SUBSCRIBER
        # ------------------------------------------------------------------
        self.create_subscription(
            Bool, Topics.EMERGENCY, self.on_emergency, COMMAND_QOS,
            callback_group=self.cb_sensors
        )
        # Servo8 rengi sadece DEGISIMDE ve TRANSIENT_LOCAL ile yayinlanir.
        # VOLATILE abone gec baglandiginda latch'lenmis rengi hic almaz ve
        # require_target_color=true profilinde gorev BOOT'ta kilitlenir.
        self.create_subscription(
            TargetColor, '/servo8/target_color', self.on_target_color, STATE_QOS,
            callback_group=self.cb_sensors
        )
        self.create_subscription(
            KamikazeStatus, Topics.KAMIKAZE_STATUS, self.on_kamikaze_status, COMMAND_QOS,
            callback_group=self.cb_sensors
        )
        self.create_subscription(
            Servo8ColorStatus, Topics.SERVO8_STATUS, self.on_servo8_status,
            STATE_QOS, callback_group=self.cb_sensors)
        self.create_subscription(
            Parkur3GuidanceStatus, '/parkur3/guidance_status',
            self.on_parkur3_guidance, STATE_QOS,
            callback_group=self.cb_sensors)
        self.create_subscription(
            Parkur3Readiness, '/parkur3/readiness',
            self.on_parkur3_readiness, STATE_QOS,
            callback_group=self.cb_sensors)
        self.create_subscription(
            Parkur3MotionStatus, Topics.PARKUR3_MOTION_STATUS,
            self.on_parkur3_motion_status, STATE_QOS,
            callback_group=self.cb_sensors)
        self.create_subscription(
            String, Topics.YOLO_DETECTIONS, self.on_yolo_detections,
            COMMAND_QOS, callback_group=self.cb_sensors)
        # These subscriptions exist only for the P3 precheck/lifecycle.  Their
        # callbacks are lightweight, but receiving full-rate Image messages in
        # P1/P2 still incurs DDS deserialization and executor scheduling cost.
        self.zed_image_sub = None
        self.camera_info_sub = None
        self.create_subscription(
            PointCloud2, Topics.FILTERED_OBSTACLE_CLOUD,
            self.on_filtered_obstacle_cloud, SENSOR_QOS,
            callback_group=self.cb_sensors)
        self.create_subscription(
            LaserScan, Topics.OBSTACLE_SEND,
            self.on_p2_obstacle_output, SENSOR_QOS,
            callback_group=self.cb_sensors)

        if MAVROS_AVAILABLE:
            self.create_subscription(
                MavrosState, Topics.MAVROS_STATE, self.on_mavros_state, SENSOR_QOS,
                callback_group=self.cb_sensors
            )
            self.create_subscription(
                WaypointReached, Topics.MAVROS_WP_REACHED, self.on_wp_reached, COMMAND_QOS,
                callback_group=self.cb_sensors
            )
            # Yuklu gorev: WP5'in cografi konumunu buradan ogreniyoruz.
            self.create_subscription(
                WaypointList, Topics.MAVROS_WAYPOINTS, self.on_waypoints, STATE_QOS,
                callback_group=self.cb_sensors
            )
            # Anlik konum: GUIDED'de WP5'e varisi mesafeyle tespit ediyoruz
            # (mission/reached sadece AUTO gorevinde tetiklenir).
            self.create_subscription(
                NavSatFix, Topics.MAVROS_GLOBAL_POS, self.on_global_pos, SENSOR_QOS,
                callback_group=self.cb_sensors
            )
        else:
            self.get_logger().warn(
                'mavros_msgs bulunamadi. Otomatik parkur gecisi PASIF. '
                'Test icin /mission/set_parkur servisini kullan.'
            )

        # ------------------------------------------------------------------
        # SERVIS SUNUCULARI
        # ------------------------------------------------------------------
        self.create_service(
            SetTargetColor, Services.SET_TARGET_COLOR, self.srv_set_target_color,
            callback_group=self.cb_clients
        )
        self.set_parkur_service = None
        if self.enable_debug_set_parkur_service:
            self.set_parkur_service = self.create_service(
                SetParkur, Services.SET_PARKUR, self.srv_set_parkur,
                callback_group=self.cb_clients
            )
            self.get_logger().warn(
                'DEBUG service enabled: /mission/set_parkur')
        self.create_service(
            Trigger, Services.EMERGENCY_STOP, self.srv_emergency_stop,
            callback_group=self.cb_clients
        )

        # ------------------------------------------------------------------
        # SERVIS ISTEMCILERI (alt sistemleri ac/kapa)
        # ------------------------------------------------------------------
        self.cli_avoid = self.create_client(
            SetBool, Services.OBSTACLE_BRIDGE_ENABLE, callback_group=self.cb_clients
        )
        self.cli_kamikaze = self.create_client(
            SetBool, Services.KAMIKAZE_ENABLE, callback_group=self.cb_clients
        )

        # MAVROS ucus modu istemcisi (AUTO/GUIDED/HOLD ayarlamak icin)
        self.cli_set_mode = None
        if MAVROS_AVAILABLE:
            self.cli_set_mode = self.create_client(
                SetMode, '/mavros/set_mode', callback_group=self.cb_clients
            )

        self._avoid_desired = None      # istenen durum
        self._avoid_applied = False     # servis tarafindan onaylanan durum
        self._avoid_future = None
        self._avoid_last_cmd_time = None
        self._kamikaze_desired = None
        self._kamikaze_applied = False
        self._kamikaze_future = None
        self._kamikaze_last_cmd_time = None
        self._mode_desired = None       # istenen ucus modu (AUTO/GUIDED/HOLD)
        self._mode_last_cmd_time = None  # son set_mode cagrisi zamani (retry icin)
        self._mode_request_start_time = None
        self._mode_grace_until = None
        self._mode_retry_count = 0
        self._mode_confirmed = False

        # ------------------------------------------------------------------
        # KONTROL DONGUSU
        # ------------------------------------------------------------------
        period = 1.0 / max(0.5, self.control_rate_hz)
        self.create_timer(period, self.control_loop, callback_group=self.cb_clients)

        self.get_logger().info('mission_manager_node basladi (STATE_BOOT)')
        self.get_logger().info(
            f'parkur1_last_wp={self.parkur1_last_wp} '
            f'parkur2_last_wp={self.parkur2_last_wp}'
        )
        # Hangi profilin yuklendigi dosya adindan degil, ETKIN bayraklardan
        # okunur. P2->P3 otonom gecisi bu ucu birden gerektirir.
        p2_autonomous = (
            self.manage_flight_mode and self.p2_send_target and
            self.enable_setpoint_publish)
        self.get_logger().warn(
            f'YETKI PROFILI: manage_flight_mode={self.manage_flight_mode} '
            f'p2_send_guided_target={self.p2_send_target} '
            f'enable_setpoint_publish={self.enable_setpoint_publish} '
            f'-> P2->P3 otonom gecis '
            f'{"ACIK (yaris)" if p2_autonomous else "KAPALI (atolye)"}')

    # ======================================================================
    # CALLBACK'LER
    # ======================================================================
    def on_emergency(self, msg: Bool):
        if msg.data and not self.emergency:
            self.get_logger().error('ACIL DURDURMA alindi (/mission/emergency)')
        self.emergency = bool(msg.data)

    def on_mavros_state(self, msg):
        was_connected = self.mavros_connected
        was_armed = self.armed
        self.mavros_connected = msg.connected
        self.armed = msg.armed
        self.flight_mode = msg.mode
        current_mode = self.flight_mode.upper()

        # One process may supervise more than one physical mission run.  A real
        # armed->disarmed edge ends the current session without issuing any FCU
        # command; the next ARM+AUTO must start with a clean waypoint history.
        if (was_armed and not self.armed and
                self.state not in (
                    MissionState.STATE_BOOT, MissionState.STATE_READY)):
            self._reset_mission_session()
            return

        # WaypointList has no source timestamp and is not a periodic heartbeat.
        # A wall-clock timeout would reject a perfectly valid long P2 leg.
        # Instead, bind the cached list to the MAVROS connection session: after
        # a disconnect it cannot be reused until a new WaypointList arrives.
        if was_connected and not self.mavros_connected:
            self.mission_valid = False
            self.mission_detail = 'invalidated_on_disconnect'
            self.wp_targets = {}
            self.reached_seqs.clear()
            self.last_reached_wp = -1
            self._mode_confirmed = False
            self._mode_last_cmd_time = None
            self._mode_retry_count = 0
            self._mode_request_start_time = self.get_clock().now()

        # HOLD, guvenli pause ve PRECHECK boyunca manager'in izin verdigi
        # normal moddur; manager'in kendi HOLD istegi override sayilamaz.
        if self._mode_allowed_in_state(current_mode):
            if (self._mode_desired and
                    current_mode == self._mode_desired.upper()):
                self._mode_confirmed = True
            return

        if (self._mode_desired and
                current_mode == self._mode_desired.upper()):
            self._mode_confirmed = True
            return

        active_request_deviation = (
            self._mode_desired is not None and self._mode_confirmed and
            self._mode_grace_expired())
        precheck_deviation = (
            self.state == MissionState.STATE_PARKUR3_PRECHECK and
            current_mode != 'HOLD')
        if ((active_request_deviation or precheck_deviation) and
                not self.operator_override):
            self.operator_override = True
            self.motion_allowed = False
            self._clear_mode_tracking()
            self.get_logger().warn(
                f'OPERATOR OVERRIDE latch: mod={self.flight_mode or "?"}; '
                'otomatik mod komutlari durduruldu')

    def on_wp_reached(self, msg):
        seq = int(msg.wp_seq)
        if not accept_reached_event(
                seq, self.mission_valid, self._mission_fresh(),
                self.mavros_connected, self.parkur2_last_wp,
                self.reached_seqs):
            self.get_logger().warn(
                f'Waypoint event reddedildi: seq={seq}; '
                f'mission={self.mission_detail}, fresh={self._mission_fresh()}, '
                f'connected={self.mavros_connected}',
                throttle_duration_sec=2.0)
            return
        self.last_reached_wp = max(self.last_reached_wp, seq)
        self.get_logger().info(f'Waypoint ulasildi (tek event): seq={seq}')

    def on_waypoints(self, msg):
        """Yuklu gorevden WP konumlarini al (Parkur-2 GUIDED hedefi icin)."""
        self.last_mission_time = self.get_clock().now()
        self.mission_current_seq = int(msg.current_seq)
        self.mission_at_start = mission_at_start(msg.current_seq)
        valid, detail, targets = validate_course_mission(
            msg.waypoints, self.parkur2_last_wp, msg.current_seq)
        changed = targets != self.wp_targets or valid != self.mission_valid
        self.mission_valid = valid
        self.mission_detail = detail
        self.wp_targets = targets if valid else {}
        if changed:
            self.get_logger().info(
                f'Gorev contract: valid={valid}, detail={detail}, '
                f'count={len(msg.waypoints)}, current_seq={msg.current_seq}; '
                f'WP{self.parkur2_last_wp}=seq {self.parkur2_last_wp}'
            )

    def on_global_pos(self, msg):
        self.last_gps_time = self.get_clock().now()
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        self.gps_valid = (
            getattr(getattr(msg, 'status', None), 'status', 0) >= 0 and
            math.isfinite(msg.latitude) and math.isfinite(msg.longitude) and
            -90.0 <= msg.latitude <= 90.0 and
            -180.0 <= msg.longitude <= 180.0
        )

    def on_target_color(self, msg: TargetColor):
        # Sartname 5.5.3.1: hedef bilgisi arac harekete BASLADIKTAN sonra
        # aktarilamaz. Gorev basladiysa (renk kilitli) yeni renk reddedilir.
        if self.target_color_locked:
            self.get_logger().warn(
                'Hedef renk gorev basladiktan sonra degistirilemez. Yok sayildi.'
            )
            return
        if not target_color_update_allowed(False, msg.color):
            self.get_logger().warn(
                'Gecersiz/unknown hedef renk session cache icin reddedildi')
            return
        self.target_color = msg.color
        self.get_logger().info(
            f'Hedef renk atandi: {COLOR_NAMES.get(msg.color, "?")} '
            f'(kaynak={msg.source})'
        )

    def on_kamikaze_status(self, msg: KamikazeStatus):
        self.kamikaze_engaged = msg.engaged
        self.kamikaze_phase = msg.phase

    def on_servo8_status(self, msg: Servo8ColorStatus):
        self.last_servo8_time = self.get_clock().now()
        self.servo8_valid = bool(msg.valid)

    def on_parkur3_guidance(self, msg: Parkur3GuidanceStatus):
        self.p3_guidance_state = str(msg.controller_state)
        self.p3_abort_reason = str(msg.abort_reason)

    def on_parkur3_readiness(self, msg: Parkur3Readiness):
        self.last_p3_readiness_time = self.get_clock().now()
        self.p3_readiness_bench_ready = bool(msg.bench_ready)
        self.p3_readiness_field_ready = bool(msg.field_motion_ready)
        self.p3_readiness_mode_valid = bool(msg.expected_mode_valid)

    def on_parkur3_motion_status(self, msg: Parkur3MotionStatus):
        self.last_p3_motion_status_time = self.get_clock().now()
        self.p3_motion_unblocked = not bool(msg.blocked)
        self.p3_motion_enable_requested = bool(msg.enable_motion)
        self.p3_motion_command_allowed = bool(msg.command_allowed)

    def on_yolo_detections(self, _msg: String):
        self.last_yolo_time = self.get_clock().now()

    def on_zed_image(self, _msg: Image):
        self.last_zed_time = self.get_clock().now()

    def on_camera_info(self, _msg: CameraInfo):
        self.last_camera_info_time = self.get_clock().now()

    def _set_p3_precheck_subscriptions(self, active):
        """Idempotently own the high-rate P3 precheck sensor inputs."""
        if active:
            if self.zed_image_sub is None:
                self.zed_image_sub = self.create_subscription(
                    Image, Topics.ZED_IMAGE, self.on_zed_image,
                    SENSOR_QOS, callback_group=self.cb_sensors)
            if self.camera_info_sub is None:
                self.camera_info_sub = self.create_subscription(
                    CameraInfo, Topics.ZED_CAMERA_INFO, self.on_camera_info,
                    SENSOR_QOS, callback_group=self.cb_sensors)
            return
        if self.zed_image_sub is not None:
            self.destroy_subscription(self.zed_image_sub)
            self.zed_image_sub = None
        if self.camera_info_sub is not None:
            self.destroy_subscription(self.camera_info_sub)
            self.camera_info_sub = None
        self.last_zed_time = None
        self.last_camera_info_time = None

    def on_filtered_obstacle_cloud(self, _msg: PointCloud2):
        self.last_p2_obstacle_time = self.get_clock().now()

    def on_p2_obstacle_output(self, _msg: LaserScan):
        self.last_p2_obstacle_output_time = self.get_clock().now()

    # ======================================================================
    # SERVISLER
    # ======================================================================
    def srv_set_target_color(self, request, response):
        if self.target_color_locked:
            response.success = False
            response.message = 'Renk kilitli (gorev basladi).'
            return response
        if request.color not in COLOR_NAMES or request.color == TargetColor.UNKNOWN:
            response.success = False
            response.message = f'Gecersiz renk: {request.color}'
            return response
        self.target_color = request.color
        response.success = True
        response.message = f'Hedef renk = {COLOR_NAMES[request.color]}'
        self.get_logger().info(response.message)
        return response

    def srv_set_parkur(self, request, response):
        # SADECE test/debug. Otomatik gecisi bypass eder.
        mapping = {
            1: MissionState.STATE_PARKUR1,
            2: MissionState.STATE_PARKUR2,
            3: MissionState.STATE_PARKUR3_PRECHECK,
        }
        if request.parkur not in mapping:
            response.success = False
            response.message = 'parkur 1,2,3 olmali'
            response.current_parkur = self.parkur
            return response
        self._transition_to(mapping[request.parkur])
        response.success = True
        response.message = f'(DEBUG) parkur -> {request.parkur}'
        response.current_parkur = self.parkur
        return response

    def srv_emergency_stop(self, request, response):
        self.emergency = True
        self._transition_to(MissionState.STATE_EMERGENCY)
        response.success = True
        response.message = 'Acil durdurma etkinlestirildi'
        return response

    # ======================================================================
    # ALT SISTEM KONTROLU
    # ======================================================================
    def _set_avoidance(self, enable: bool):
        """obstacle_bridge yayinini ac/kapa (idempotent, non-blocking)."""
        if self._avoid_desired != bool(enable):
            self._avoid_last_cmd_time = None
        self._avoid_desired = bool(enable)
        self._ensure_avoidance()

    def _ensure_avoidance(self):
        if (self._avoid_desired is None or
                self._avoid_applied == self._avoid_desired):
            return
        now = self.get_clock().now()
        if self._avoid_future is not None:
            # Yanit gelmeyen tek bir istek tum yaris boyunca engel akisini
            # sessizce kapatmasin: zaman asiminda istegi birak ve yenile.
            if not self._service_call_expired(self._avoid_last_cmd_time, now):
                return
            self._avoid_future.cancel()
            self._avoid_future = None
            self.get_logger().error(
                'obstacle_bridge/enable yaniti gelmedi '
                f'({self.service_response_timeout_s:.1f}s); istek yenileniyor')
        if self._avoid_last_cmd_time is not None:
            elapsed = (now - self._avoid_last_cmd_time).nanoseconds / 1e9
            if elapsed < self.mode_retry_period:
                return
        if not self.cli_avoid.service_is_ready():
            self.get_logger().warn(
                'obstacle_bridge/enable servisi hazir degil; tekrar denenecek',
                throttle_duration_sec=5.0
            )
            return
        req = SetBool.Request()
        requested = self._avoid_desired
        req.data = requested
        self._avoid_future = self.cli_avoid.call_async(req)
        self._avoid_last_cmd_time = now
        self._avoid_future.add_done_callback(
            lambda future: self._on_avoidance_result(future, requested)
        )

    def _service_call_expired(self, sent_at, now):
        """Bekleyen bir SetBool isteginin yanitsiz kaldigini bildir."""
        if sent_at is None:
            return True
        return ((now - sent_at).nanoseconds / 1e9 >=
                self.service_response_timeout_s)

    def _on_avoidance_result(self, future, requested):
        # Zaman asimindan sonra gelen gec yanit, yeni istegi iptal etmesin.
        if self._avoid_future is not future:
            return
        self._avoid_future = None
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'Engel kacinma servis hatasi: {exc}; tekrar denenecek')
            return
        if response is not None and response.success:
            self._avoid_applied = requested
            self.get_logger().info(
                f'Engel kacinma -> {"ACIK" if requested else "KAPALI"}')
        else:
            detail = getattr(response, 'message', 'yanit yok')
            self.get_logger().error(
                f'Engel kacinma istegi reddedildi: {detail}; tekrar denenecek')

    def _set_kamikaze(self, enable: bool):
        if self._kamikaze_desired != bool(enable):
            self._kamikaze_last_cmd_time = None
        self._kamikaze_desired = bool(enable)
        self._ensure_kamikaze()

    def _ensure_kamikaze(self):
        if (self._kamikaze_desired is None or
                self._kamikaze_applied == self._kamikaze_desired):
            return
        now = self.get_clock().now()
        if self._kamikaze_future is not None:
            if not self._service_call_expired(
                    self._kamikaze_last_cmd_time, now):
                return
            self._kamikaze_future.cancel()
            self._kamikaze_future = None
            self.get_logger().error(
                'kamikaze/enable yaniti gelmedi '
                f'({self.service_response_timeout_s:.1f}s); istek yenileniyor')
        if self._kamikaze_last_cmd_time is not None:
            elapsed = (now - self._kamikaze_last_cmd_time).nanoseconds / 1e9
            if elapsed < self.mode_retry_period:
                return
        if not self.cli_kamikaze.service_is_ready():
            self.get_logger().warn(
                'kamikaze/enable servisi hazir degil; tekrar denenecek',
                throttle_duration_sec=5.0
            )
            return
        req = SetBool.Request()
        requested = self._kamikaze_desired
        req.data = requested
        self._kamikaze_future = self.cli_kamikaze.call_async(req)
        self._kamikaze_last_cmd_time = now
        self._kamikaze_future.add_done_callback(
            lambda future: self._on_kamikaze_result(future, requested)
        )

    def _on_kamikaze_result(self, future, requested):
        if self._kamikaze_future is not future:
            return
        self._kamikaze_future = None
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'Kamikaze servis hatasi: {exc}; tekrar denenecek')
            return
        if response is not None and response.success:
            self._kamikaze_applied = requested
            self.get_logger().info(
                f'Kamikaze -> {"ACIK" if requested else "KAPALI"}')
        else:
            detail = getattr(response, 'message', 'yanit yok')
            self.get_logger().error(
                f'Kamikaze istegi reddedildi: {detail}; tekrar denenecek')

    def _ensure_subsystems(self):
        """Gec acilan veya gecici hata veren servisleri durum tutana kadar dene."""
        self._ensure_avoidance()
        self._ensure_kamikaze()

    def _startup_missing(self):
        """BOOT'tan cikmadan once zorunlu saglik kosullarini listele."""
        missing = []
        if MAVROS_AVAILABLE and not self.mavros_connected:
            missing.append('MAVROS baglantisi')
        if self.require_target_color and not self._target_color_ready():
            missing.append('hedef renk')
        if self.require_gps and not self.gps_valid:
            missing.append('gecerli GPS')
        if self.require_mission and not self.mission_valid:
            missing.append('yuklu gorev/' + self.mission_detail)
        elif self.require_mission and not self._mission_fresh():
            missing.append('yuklu gorev/stale')
        if (self.require_mission and self.mission_valid and
                not self.mission_at_start):
            missing.append('mission_not_at_start')
        if self.require_companion_nodes:
            available = {name.lstrip('/') for name in self.get_node_names()}
            absent = [
                name for name in self.required_companion_nodes
                if name not in available
            ]
            if absent:
                missing.append('dugumler=' + ','.join(absent))
        return missing

    def _set_mode(self, mode: str):
        """State girisinde sinirli sureli ve sinirli sayida mod istegi baslat."""
        if not mode_request_allowed(
                self.manage_flight_mode, mode, self.operator_override):
            return
        now = self.get_clock().now()
        self._mode_desired = mode.upper()
        self._mode_last_cmd_time = None
        self._mode_request_start_time = now
        self._mode_grace_until = now + Duration(
            seconds=self.mode_transition_grace_s)
        self._mode_retry_count = 0
        self._mode_confirmed = (
            self.flight_mode.upper() == self._mode_desired)
        self._ensure_flight_mode()

    def _mode_grace_expired(self):
        return (self._mode_grace_until is None or
                self.get_clock().now() >= self._mode_grace_until)

    def _mode_allowed_in_state(self, mode):
        if self.state == MissionState.STATE_HOLD_OR_SAFE_PAUSE:
            return mode == 'HOLD'
        if self.state == MissionState.STATE_PARKUR3_PRECHECK:
            return mode == ('GUIDED' if self.p3_guided_handshake_started
                            else 'HOLD')
        if self.state == MissionState.STATE_PARKUR3_GUIDED_READY:
            return mode == 'GUIDED'
        return False

    def _clear_mode_tracking(self):
        """Eski manager mod isteginin override kararina sizmasini engelle."""
        self._mode_desired = None
        self._mode_confirmed = False
        self._mode_grace_until = None
        self._mode_request_start_time = None
        self._mode_last_cmd_time = None
        self._mode_retry_count = 0

    def _reset_mission_session(self):
        """Return companion-owned latches to BOOT after a physical disarm."""
        self.state = MissionState.STATE_BOOT
        self.parkur = 0
        self.last_reached_wp = -1
        self.current_wp = 0
        self.reached_seqs.clear()
        self.operator_override = False
        self.motion_allowed = False
        self.precheck_passed = False
        self.target_color_locked = False
        self.transition_reason = 'disarm_edge_session_reset'
        self._clear_mode_tracking()

        self.dist_to_wp5 = None
        self.mission_at_start = mission_at_start(self.mission_current_seq)
        self.p2_finish_candidate_time = None
        self.p2_finish_candidate = False
        self.p2_finish_confirmed = False
        self.p2_target_issued = False
        self.last_p2_target_publish_time = None
        self.last_p2_obstacle_time = None
        self.p2_obstacle_authority_start = None
        self.last_p2_obstacle_output_time = None
        self.p2_target_authority_ready = False
        self.p2_blocking_reason = 'wrong_state'
        self.p2_critical_fault = False
        self.safe_pause_start_time = None

        self.parkur3_enter_time = None
        self.p3_guided_handshake_started = False
        self.p3_guidance_state = ''
        self.p3_abort_reason = ''
        self.last_p3_readiness_time = None
        self.p3_readiness_bench_ready = False
        self.p3_readiness_field_ready = False
        self.p3_readiness_mode_valid = False
        self.last_p3_motion_status_time = None
        self.p3_motion_unblocked = False
        self.p3_motion_enable_requested = False
        self.p3_motion_command_allowed = False
        self.p3_critical_fault = False

        if hasattr(self, 'zed_image_sub'):
            self._set_p3_precheck_subscriptions(False)
        self._set_avoidance(False)
        self._set_kamikaze(False)
        self.get_logger().info(
            'Mission session reset: armed->disarmed; yeni ARM+AUTO bekleniyor')

    def _ensure_flight_mode(self):
        """Yalniz aktif state-giris penceresinde bounded retry yap."""
        if (not self.manage_flight_mode or not self.mavros_connected or
                self._mode_desired is None or
                self.operator_override or self._mode_confirmed):
            return
        if not MAVROS_AVAILABLE or self.cli_set_mode is None:
            return
        if self.flight_mode.upper() == self._mode_desired.upper():
            self._mode_confirmed = True
            return
        now = self.get_clock().now()
        elapsed_total = (now - self._mode_request_start_time).nanoseconds / 1e9
        since_last = None
        if self._mode_last_cmd_time is not None:
            since_last = (
                now - self._mode_last_cmd_time).nanoseconds / 1e9
        if not mode_retry_allowed(
                connected=self.mavros_connected,
                elapsed_s=elapsed_total,
                timeout_s=self.hold_confirm_timeout_s,
                retry_count=self._mode_retry_count,
                max_retries=self.mode_command_max_retries,
                since_last_s=since_last,
                retry_interval_s=self.mode_command_timeout_s):
            self.get_logger().error(
                f'Mod istegi sinirina ulasildi: {self._mode_desired}; '
                f'deneme={self._mode_retry_count}, sure={elapsed_total:.1f}s. '
                'State guvenli sekilde bekliyor.',
                throttle_duration_sec=5.0)
            return
        if not self.cli_set_mode.service_is_ready():
            return
        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = self._mode_desired   # 'AUTO' / 'GUIDED' / 'HOLD'
        self.cli_set_mode.call_async(req)
        self._mode_last_cmd_time = now
        self._mode_retry_count += 1
        self.get_logger().warn(
            f'Ucus modu istendi -> {self._mode_desired} '
            f'(deneme {self._mode_retry_count}/{self.mode_command_max_retries}, '
            f'su anki: {self.flight_mode or "?"})'
        )

    def _transition_to(self, new_state: int, reason=''):
        if new_state == self.state:
            return
        old = self.state
        self.state = new_state
        if (old == MissionState.STATE_PARKUR2 and new_state not in (
                MissionState.STATE_PARKUR2_FINISH_DETECTED,
                MissionState.STATE_HOLD_OR_SAFE_PAUSE)):
            # Obstacle transport belongs only to the P2 sensor lifecycle.
            self._set_avoidance(False)
        if hasattr(self, 'zed_image_sub'):
            self._set_p3_precheck_subscriptions(
                p3_precheck_sensor_required(new_state))
        self.transition_reason = reason or (
            f'{self._state_name(old)}->{self._state_name(new_state)}')

        if new_state == MissionState.STATE_PARKUR1:
            self.parkur = 1
            self.target_color_locked = True   # gorev basladi, renk kilitle
            self._set_mode(self.parkur1_mode)   # AUTO: yuklu waypoint gorevi
            self._set_avoidance(False)
            self._set_kamikaze(False)
        elif new_state == MissionState.STATE_PARKUR2:
            self.parkur = 2
            self._set_mode(self.parkur2_mode)   # AUTO + BendyRuler
            # Sensor transport is independent of movement authority.  Start
            # feeding FCU obstacle data immediately in P2; WP5 target authority
            # remains fail-closed until actual GUIDED is confirmed.
            self._set_avoidance(True)
            self._set_kamikaze(False)
            self.p2_finish_candidate = False
            self.p2_finish_confirmed = False
            self.p2_target_issued = False
            self.last_p2_obstacle_time = None
            self.p2_obstacle_authority_start = self.get_clock().now()
            self.last_p2_obstacle_output_time = None
            self.p2_critical_fault = False
        elif new_state == MissionState.STATE_PARKUR2_FINISH_DETECTED:
            self.parkur = 2
            self.motion_allowed = False
            self.precheck_passed = False
            self.p2_target_issued = False
            self.p2_target_authority_ready = False
            self.last_p2_target_publish_time = None
            self.p2_blocking_reason = 'p2_finish_detected'
            self._set_kamikaze(False)
        elif new_state == MissionState.STATE_HOLD_OR_SAFE_PAUSE:
            self.parkur = 2
            self.motion_allowed = False
            self.precheck_passed = False
            self.safe_pause_start_time = None
            self._set_mode('HOLD')
            self._set_kamikaze(False)
        elif new_state == MissionState.STATE_PARKUR3_PRECHECK:
            self.parkur = 3
            self.motion_allowed = False
            self.precheck_passed = False
            self._clear_mode_tracking()
            self._set_avoidance(False)
            self._set_kamikaze(False)
            self.p3_guided_handshake_started = False
            self.p3_critical_fault = False
        elif new_state == MissionState.STATE_PARKUR3_GUIDED_READY:
            self.parkur = 3
            self.motion_allowed = False
            self._set_avoidance(False)
            self._set_kamikaze(False)
        elif new_state in (
                MissionState.STATE_PARKUR3_SEARCH,
                MissionState.STATE_PARKUR3_ALIGN,
                MissionState.STATE_PARKUR3_ATTACK,
                MissionState.STATE_PARKUR3_REACQUIRE,
                MissionState.STATE_PARKUR3_TERMINAL_ATTACK):
            self.parkur = 3
            self.motion_allowed = False  # production safety default
            self._set_mode(self.parkur3_mode)
            self._set_avoidance(False)
            self._set_kamikaze(False)
        elif new_state == MissionState.STATE_PARKUR3_IMPACT_CONFIRMED:
            self.parkur = 3
            self.motion_allowed = False
            self._set_kamikaze(False)
            self._set_mode('HOLD')
        elif new_state in (
                MissionState.STATE_PARKUR3_ABORT,
                MissionState.STATE_DONE_HOLD):
            self.parkur = 3
            self.motion_allowed = False
            self._set_mode('HOLD')
            self._set_avoidance(False)
            self._set_kamikaze(False)
        elif new_state == MissionState.STATE_PARKUR3:
            self.parkur = 3
            # Asama 1: legacy Parkur-3 state'i hareket/mod baslatmaz.
            self._set_avoidance(False)
            self._set_kamikaze(False)
            self.parkur3_enter_time = self.get_clock().now()
        elif new_state == MissionState.STATE_DONE:
            self._set_avoidance(False)
            self._set_kamikaze(False)
        elif new_state == MissionState.STATE_EMERGENCY:
            self._set_mode(self.emergency_mode)  # HOLD: araci durdur
            self._set_avoidance(False)
            self._set_kamikaze(False)

        self.get_logger().info(
            f'DURUM GECISI: {self._state_name(old)} -> '
            f'{self._state_name(new_state)}; neden={self.transition_reason}'
        )

    @staticmethod
    def _state_name(s):
        return {
            MissionState.STATE_BOOT: 'BOOT',
            MissionState.STATE_READY: 'READY',
            MissionState.STATE_PARKUR1: 'PARKUR1',
            MissionState.STATE_PARKUR2: 'PARKUR2',
            MissionState.STATE_PARKUR3: 'PARKUR3',
            MissionState.STATE_DONE: 'DONE',
            MissionState.STATE_EMERGENCY: 'EMERGENCY',
            MissionState.STATE_PARKUR2_FINISH_DETECTED: 'PARKUR2_FINISH_DETECTED',
            MissionState.STATE_HOLD_OR_SAFE_PAUSE: 'HOLD_OR_SAFE_PAUSE',
            MissionState.STATE_PARKUR3_PRECHECK: 'PARKUR3_PRECHECK',
            MissionState.STATE_PARKUR3_GUIDED_READY: 'PARKUR3_GUIDED_READY',
            MissionState.STATE_PARKUR3_TRACKING: 'PARKUR3_TRACKING',
            MissionState.STATE_PARKUR3_TARGET_LOST: 'PARKUR3_TARGET_LOST',
            MissionState.STATE_PARKUR3_FINISHED: 'PARKUR3_FINISHED',
            MissionState.STATE_DONE_HOLD: 'DONE_HOLD',
            MissionState.STATE_PARKUR3_SEARCH: 'PARKUR3_SEARCH',
            MissionState.STATE_PARKUR3_ALIGN: 'PARKUR3_ALIGN',
            MissionState.STATE_PARKUR3_ATTACK: 'PARKUR3_ATTACK',
            MissionState.STATE_PARKUR3_REACQUIRE: 'PARKUR3_REACQUIRE',
            MissionState.STATE_PARKUR3_TERMINAL_ATTACK: 'PARKUR3_TERMINAL_ATTACK',
            MissionState.STATE_PARKUR3_IMPACT_CONFIRMED: 'PARKUR3_IMPACT_CONFIRMED',
            MissionState.STATE_PARKUR3_ABORT: 'PARKUR3_ABORT',
        }.get(s, '?')

    # ======================================================================
    # ANA DURUM MAKINESI
    # ======================================================================
    def control_loop(self):
        if self.emergency and self.state != MissionState.STATE_EMERGENCY:
            self._transition_to(MissionState.STATE_EMERGENCY)

        # P2 obstacle injection tek authority sahibidir. BOOT/READY/P1/P3'te
        # stale barrier dahil /mavros/obstacle/send akisi authoritative olamaz.
        if self.state not in (
                MissionState.STATE_PARKUR2,
                MissionState.STATE_PARKUR2_FINISH_DETECTED,
                MissionState.STATE_HOLD_OR_SAFE_PAUSE):
            self._set_avoidance(False)

        # Istenen ucus modu tutmadiysa yeniden dene (call_async gonder-unut).
        self._ensure_flight_mode()
        self._ensure_subsystems()

        if self.state == MissionState.STATE_BOOT:
            missing = self._startup_missing()
            if not missing:
                self._transition_to(MissionState.STATE_READY)
            else:
                self.get_logger().warn(
                    'BOOT bekliyor: ' + '; '.join(missing),
                    throttle_duration_sec=5.0
                )

        elif self.state == MissionState.STATE_READY:
            # START = arac arm + AUTO mod (sartname: baslat komutu YKI/RC'den).
            started = mission_start_allowed(
                armed=self.armed, actual_mode=self.flight_mode,
                at_start=self.mission_at_start,
                target_color_required=self.require_target_color,
                target_color_ready=self._target_color_ready())
            if not MAVROS_AVAILABLE:
                started = False  # MAVROS yoksa otomatik baslama; SetParkur ile test et
            if self.auto_start and started:
                self._transition_to(MissionState.STATE_PARKUR1)

        elif self.state == MissionState.STATE_PARKUR1:
            self.current_wp = min(self.last_reached_wp + 1, self.parkur1_last_wp)
            if (self.mavros_connected and self._mission_fresh() and
                    self.flight_mode.upper() == self.parkur1_mode.upper() and
                    self.parkur1_last_wp in self.reached_seqs):
                self._transition_to(MissionState.STATE_PARKUR2)

        elif self.state == MissionState.STATE_PARKUR2:
            self.current_wp = self.parkur2_last_wp
            if self._avoid_desired is not True:
                self.p2_obstacle_authority_start = self.get_clock().now()
                self.last_p2_obstacle_time = None
            self._set_avoidance(True)
            if critical_heartbeat_stale(
                    active=self.p2_target_issued,
                    age_s=self._age(self.last_p2_obstacle_output_time),
                    timeout_s=self.p2_obstacle_output_timeout_s):
                self.p2_critical_fault = True
                self.p2_blocking_reason = 'critical_obstacle_output_stale'
                self._transition_to(
                    MissionState.STATE_HOLD_OR_SAFE_PAUSE,
                    'P2 CRITICAL: obstacle output heartbeat stale')
                self._publish_state()
                return
            self._parkur2_navigate()
            finish_candidate = (
                self.mavros_connected and
                self.flight_mode.upper() == self.parkur2_mode.upper() and
                self.p2_target_issued and
                self._parkur2_arrived())
            self.p2_finish_candidate = bool(finish_candidate)
            if finish_candidate:
                if self.p2_finish_candidate_time is None:
                    self.p2_finish_candidate_time = self.get_clock().now()
                elapsed = (
                    self.get_clock().now() - self.p2_finish_candidate_time
                ).nanoseconds / 1e9
                if elapsed >= self.p2_finish_confirm_s:
                    self.p2_finish_confirmed = True
                    gps_note = (
                        'GPS valid/fresh' if self._gps_fresh()
                        else 'GPS gecersiz/stale')
                    self._transition_to(
                        MissionState.STATE_PARKUR2_FINISH_DETECTED,
                        f'WP{self.parkur2_last_wp} bitis {elapsed:.1f}s '
                        f'dogrulandi; {gps_note}')
            else:
                self.p2_finish_candidate_time = None

        elif self.state == MissionState.STATE_PARKUR2_FINISH_DETECTED:
            self._transition_to(
                MissionState.STATE_HOLD_OR_SAFE_PAUSE,
                'Parkur-2 bitisi dogrulandi; guvenli HOLD istendi')

        elif self.state == MissionState.STATE_HOLD_OR_SAFE_PAUSE:
            if self.flight_mode.upper() == 'HOLD':
                if self.safe_pause_start_time is None:
                    self.safe_pause_start_time = self.get_clock().now()
                    # Vehicle stationary: stop injection, then let the FCU OA
                    # database expire before P3 may acquire GUIDED authority.
                    self._set_avoidance(False)
                elapsed = (
                    self.get_clock().now() - self.safe_pause_start_time
                ).nanoseconds / 1e9
                clear_wait = max(
                    self.safe_pause_s, self.p2_obstacle_clear_wait_s)
                if (elapsed >= clear_wait and
                        self._avoid_applied is False):
                    self._transition_to(
                        MissionState.STATE_PARKUR3_PRECHECK,
                        f'HOLD/OA-clear {elapsed:.1f}s dogrulandi; '
                        'Parkur-3 precheck')
            else:
                self.safe_pause_start_time = None

        elif self.state == MissionState.STATE_PARKUR3_PRECHECK:
            self.motion_allowed = False
            checks = self._precheck_status()
            self.precheck_passed = all(checks.values())
            failed = [name for name, passed in checks.items() if not passed]
            self.precheck_detail = (
                'PRECHECK PASSED (HSV-only; motion safety gate kapali)'
                if self.precheck_passed
                else 'PRECHECK bekliyor: ' + ','.join(failed))
            self.transition_reason = self.precheck_detail
            self.get_logger().info(
                self.precheck_detail,
                throttle_duration_sec=2.0)
            readiness_fresh = (
                self._age(self.last_p3_readiness_time) <=
                self.p3_readiness_timeout_s)
            pre_mode_readiness_ok = (
                readiness_fresh and self.p3_readiness_bench_ready)
            if (self.precheck_passed and pre_mode_readiness_ok and
                    self.p3_guidance_state == 'PARKUR3_SEARCH' and
                    not self.p3_guided_handshake_started):
                self.p3_guided_handshake_started = True
                self._set_mode(self.parkur3_mode)
                self.transition_reason = 'P3 readiness; GUIDED confirmation bekleniyor'
            if (self.p3_guided_handshake_started and
                    self._p3_release_readiness_ok() and
                    self.p3_readiness_mode_valid and
                    self.flight_mode.upper() == self.parkur3_mode.upper() ==
                    'GUIDED'):
                self._transition_to(
                    MissionState.STATE_PARKUR3_GUIDED_READY,
                    'P3 GUIDED actual mode/readiness confirmed')

        elif self.state == MissionState.STATE_PARKUR3_GUIDED_READY:
            readiness_ok = (
                self._p3_release_readiness_ok() and
                self.p3_readiness_mode_valid)
            if (readiness_ok and self.flight_mode.upper() == 'GUIDED' and
                    self.p3_guidance_state == 'PARKUR3_SEARCH'):
                self._transition_to(
                    MissionState.STATE_PARKUR3_SEARCH,
                    'P3 GUIDED_READY; SEARCH authority released')

        elif self.state in (
                MissionState.STATE_PARKUR3_SEARCH,
                MissionState.STATE_PARKUR3_ALIGN,
                MissionState.STATE_PARKUR3_ATTACK,
                MissionState.STATE_PARKUR3_REACQUIRE,
                MissionState.STATE_PARKUR3_TERMINAL_ATTACK,
                MissionState.STATE_PARKUR3_IMPACT_CONFIRMED):
            if (self._p3_race_authority_requested() and
                    not self._p3_release_readiness_ok()):
                self.p3_critical_fault = True
                self._transition_to(
                    MissionState.STATE_PARKUR3_ABORT,
                    'P3 CRITICAL: runtime readiness lost')
                self._publish_state()
                return
            if critical_heartbeat_stale(
                    active=(self.state !=
                            MissionState.STATE_PARKUR3_IMPACT_CONFIRMED),
                    age_s=self._age(self.last_p3_motion_status_time),
                    timeout_s=0.5):
                self.p3_critical_fault = True
                self._transition_to(
                    MissionState.STATE_PARKUR3_ABORT,
                    'P3 CRITICAL: motion adapter heartbeat stale')
                self._publish_state()
                return
            mapping = {
                'PARKUR3_SEARCH': MissionState.STATE_PARKUR3_SEARCH,
                'PARKUR3_ALIGN': MissionState.STATE_PARKUR3_ALIGN,
                'PARKUR3_ATTACK': MissionState.STATE_PARKUR3_ATTACK,
                'PARKUR3_REACQUIRE': MissionState.STATE_PARKUR3_REACQUIRE,
                'PARKUR3_TERMINAL_ATTACK': MissionState.STATE_PARKUR3_TERMINAL_ATTACK,
                'PARKUR3_IMPACT_CONFIRMED': MissionState.STATE_PARKUR3_IMPACT_CONFIRMED,
                'DONE_HOLD': MissionState.STATE_DONE_HOLD,
                'PARKUR3_ABORT': MissionState.STATE_PARKUR3_ABORT,
            }
            desired = mapping.get(self.p3_guidance_state)
            if self.state == MissionState.STATE_PARKUR3_IMPACT_CONFIRMED:
                desired = (
                    MissionState.STATE_DONE_HOLD
                    if p3_done_hold_allowed(
                        impact_confirmed=True,
                        guidance_done=(self.p3_guidance_state == 'DONE_HOLD'),
                        actual_mode=self.flight_mode)
                    else None)
            if desired is not None and desired != self.state:
                self._transition_to(desired, 'HSV guidance: ' + self.p3_guidance_state)

        elif self.state == MissionState.STATE_PARKUR3_ABORT:
            # Abort is latched. HOLD is requested on entry.
            pass

        elif self.state == MissionState.STATE_DONE_HOLD:
            # Terminal state: explicit restart/reset is required for a new mission.
            pass

        elif self.state == MissionState.STATE_PARKUR3:
            if self.kamikaze_engaged:
                self._transition_to(MissionState.STATE_DONE)
            elif self.parkur3_enter_time is not None:
                elapsed = (self.get_clock().now() - self.parkur3_enter_time).nanoseconds / 1e9
                if elapsed > self.kamikaze_timeout_s:
                    self.get_logger().warn(
                        f'Kamikaze zaman asimi ({elapsed:.0f}s). DONE.'
                    )
                    self._transition_to(MissionState.STATE_DONE)

        self._publish_state()

    def _age(self, stamp):
        if stamp is None:
            return math.inf
        return max(0.0, (
            self.get_clock().now() - stamp).nanoseconds / 1e9)

    def _gps_fresh(self):
        return self.gps_valid and self._age(self.last_gps_time) <= self.zed_timeout_s

    def _target_color_ready(self):
        return bool(
            self.target_color in (
                TargetColor.RED, TargetColor.GREEN, TargetColor.BLACK) and
            self.servo8_valid and
            self._age(self.last_servo8_time) <= self.servo8_timeout_s)

    def _mission_fresh(self):
        return (self.mission_valid and self.last_mission_time is not None and
                self.mavros_connected)

    def _p2_obstacle_fresh(self):
        return (
            self._avoid_applied is True and
            self.p2_obstacle_authority_start is not None and
            self.last_p2_obstacle_time is not None and
            self.last_p2_obstacle_time >= self.p2_obstacle_authority_start and
            self._age(self.last_p2_obstacle_time) <=
            self.p2_obstacle_timeout_s)

    def _p2_obstacle_output_fresh(self):
        return (
            self.last_p2_obstacle_output_time is not None and
            self._age(self.last_p2_obstacle_output_time) <=
            self.p2_obstacle_output_timeout_s)

    def _p3_race_authority_requested(self):
        return (self.p3_motion_enable_requested and
                self.p3_motion_command_allowed)

    def _p3_release_readiness_ok(self):
        if self._age(self.last_p3_readiness_time) > self.p3_readiness_timeout_s:
            return False
        if self._p3_race_authority_requested():
            return (
                self._age(self.last_p3_motion_status_time) <= 0.5 and
                self.p3_readiness_field_ready)
        return self.p3_readiness_bench_ready

    def _p2_authority(self):
        target = self.wp_targets.get(self.parkur2_last_wp)
        target_valid = (
            target is not None and
            coordinate_is_valid(float(target[0]), float(target[1])))
        ready, reason = p2_target_authority(
            in_parkur2=self.state == MissionState.STATE_PARKUR2,
            connected=self.mavros_connected,
            armed=self.armed,
            mission_valid=self.mission_valid,
            mission_session_valid=self._mission_fresh(),
            guided_confirmed=(
                self.flight_mode.upper() == self.parkur2_mode.upper() == 'GUIDED'),
            send_target=self.p2_send_target,
            setpoint_publish=self.enable_setpoint_publish,
            operator_override=self.operator_override,
            emergency=self.emergency,
            target_valid=target_valid,
            obstacle_fresh=self._p2_obstacle_fresh(),
            obstacle_output_fresh=self._p2_obstacle_output_fresh())
        self.p2_target_authority_ready = ready
        self.p2_blocking_reason = reason
        return ready

    def _precheck_status(self):
        return {
            'servo8_topic': self.last_servo8_time is not None,
            'servo8_valid': (
                self.servo8_valid and
                self._age(self.last_servo8_time) <= self.servo8_timeout_s),
            'zed_image_fresh': self._age(self.last_zed_time) <= self.zed_timeout_s,
            'zed_camera_info_fresh': (
                self._age(self.last_camera_info_time) <= self.zed_timeout_s),
            'yolo_fresh': self._age(self.last_yolo_time) <= self.yolo_timeout_s,
            'mavros_connected': self.mavros_connected,
            'operator_override_clear': not self.operator_override,
            'emergency_clear': not self.emergency,
        }

    # ======================================================================
    # PARKUR-2 GUIDED NAVIGASYONU
    # ======================================================================
    def _parkur2_navigate(self):
        """WP5'i GUIDED hedefi olarak yayinla.

        Manevra ve motor kontrolu ArduPilot'ta kalir: BendyRuler bu hedefe
        giderken ZED'den beslenen engellerden kacar. Biz sadece hedefi
        tazeleriz (GUIDED surekli hedef ister).
        """
        if not self._p2_authority() or self.guided_target_pub is None:
            return
        target = self.wp_targets.get(self.parkur2_last_wp)
        if target is None:
            self.get_logger().warn(
                f'WP{self.parkur2_last_wp} konumu bilinmiyor '
                f'(gorev yuklu mu?). GUIDED hedefi gonderilemiyor.',
                throttle_duration_sec=5.0
            )
            return

        lat, lon = target
        msg = GeoPoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.latitude = float(lat)
        msg.pose.position.longitude = float(lon)
        msg.pose.position.altitude = float(self.p2_target_alt)
        msg.pose.orientation.w = 1.0
        self.guided_target_pub.publish(msg)
        self.last_p2_target_publish_time = self.get_clock().now()
        self.p2_target_issued = True

    def _parkur2_arrived(self) -> bool:
        """WP5'e varildi mi? GUIDED'de mission/reached tetiklenmez, mesafe olceriz."""
        # AUTO'da kalmayi secen kurulumlar icin wp_reached de kabul edilir.
        if not (self.mavros_connected and self._mission_fresh()):
            return False
        if self.parkur2_last_wp in self.reached_seqs:
            return True

        target = self.wp_targets.get(self.parkur2_last_wp)
        if target is None or self.current_lat is None or not self._gps_fresh():
            return False

        self.dist_to_wp5 = haversine_m(
            self.current_lat, self.current_lon, target[0], target[1]
        )
        if self.dist_to_wp5 <= self.p2_arrival_radius:
            self.get_logger().info(
                f'WP{self.parkur2_last_wp} varis: {self.dist_to_wp5:.1f} m '
                f'(esik {self.p2_arrival_radius:.1f} m)'
            )
            return True
        return False

    def _publish_state(self):
        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'mission'
        msg.state = self.state
        msg.parkur = self.parkur
        msg.current_wp = int(self.current_wp)
        msg.last_reached_wp = int(self.last_reached_wp)
        msg.avoidance_active = bool(self._avoid_applied)
        msg.kamikaze_active = bool(self._kamikaze_applied)
        msg.armed = self.armed
        msg.flight_mode = self.flight_mode
        msg.operator_override = self.operator_override
        msg.motion_allowed = self.motion_allowed
        msg.precheck_passed = self.precheck_passed
        msg.transition_reason = self.transition_reason
        dist_text = (
            f' d={self.dist_to_wp5:.1f}m'
            if (self.state == MissionState.STATE_PARKUR2 and
                self.dist_to_wp5 is not None)
            else ''
        )
        expected_mode = self._expected_mode_for_state()
        mode_ok, mode_handshake = mode_handshake_status(
            connected=self.mavros_connected,
            actual_mode=self.flight_mode,
            expected_mode=expected_mode,
            operator_override=self.operator_override)
        controller_owner = self._controller_owner(mode_ok)
        p2_obstacle_authority = bool(
            self._avoid_applied and
            self.state == MissionState.STATE_PARKUR2)
        p3_motion_authority = bool(
            self.p3_motion_unblocked and
            self._age(self.last_p3_motion_status_time) <= 0.5)
        msg.info = (
            f'{self._state_name(self.state)} '
            f'wp={self.current_wp}/{self.last_reached_wp} '
            f'renk={COLOR_NAMES.get(self.target_color, "?")}{dist_text} '
            f'p2_expected={self.parkur2_mode.upper()} '
            f'p2_mode_ok={self.flight_mode.upper() == self.parkur2_mode.upper()} '
            f'p2_target_valid={self.parkur2_last_wp in self.wp_targets} '
            f'p2_publish_enabled={p2_setpoint_allowed(self.p2_send_target, self.enable_setpoint_publish)} '  # noqa: E501
            f'p2_authority={self.p2_target_authority_ready} '
            f'p2_obstacle_fresh={self._p2_obstacle_fresh()} '
            f'p2_finish_candidate={self.p2_finish_candidate} '
            f'p2_finish_confirmed={self.p2_finish_confirmed} '
            f'p2_block={self.p2_blocking_reason} '
            f'expected_mode={expected_mode or "NONE"} '
            f'mode_handshake={mode_handshake} '
            f'controller_owner={controller_owner} '
            f'p2_obstacle_authority={p2_obstacle_authority} '
            f'p3_motion_authority={p3_motion_authority}'
        )
        self.state_pub.publish(msg)

    def _expected_mode_for_state(self):
        if self.state in (MissionState.STATE_READY,
                          MissionState.STATE_PARKUR1):
            return self.parkur1_mode.upper()
        if self.state == MissionState.STATE_PARKUR2:
            return self.parkur2_mode.upper()
        if self.state in (
                MissionState.STATE_PARKUR2_FINISH_DETECTED,
                MissionState.STATE_HOLD_OR_SAFE_PAUSE,
                MissionState.STATE_PARKUR3_PRECHECK,
                MissionState.STATE_PARKUR3_IMPACT_CONFIRMED,
                MissionState.STATE_DONE_HOLD,
                MissionState.STATE_PARKUR3_ABORT):
            if (self.state == MissionState.STATE_PARKUR3_PRECHECK and
                    self.p3_guided_handshake_started):
                return self.parkur3_mode.upper()
            return 'HOLD'
        if self.state in (
                MissionState.STATE_PARKUR3_GUIDED_READY,
                MissionState.STATE_PARKUR3_SEARCH,
                MissionState.STATE_PARKUR3_ALIGN,
                MissionState.STATE_PARKUR3_ATTACK,
                MissionState.STATE_PARKUR3_REACQUIRE,
                MissionState.STATE_PARKUR3_TERMINAL_ATTACK):
            return self.parkur3_mode.upper()
        return ''

    def _controller_owner(self, mode_ok):
        if self.state == MissionState.STATE_PARKUR1 and mode_ok:
            return 'FCU_AUTO'
        if (self.state == MissionState.STATE_PARKUR2 and mode_ok and
                self.p2_target_authority_ready):
            return 'P2_GUIDED_POSITION'
        if self.state in (
                MissionState.STATE_PARKUR2_FINISH_DETECTED,
                MissionState.STATE_HOLD_OR_SAFE_PAUSE,
                MissionState.STATE_PARKUR3_PRECHECK,
                MissionState.STATE_PARKUR3_IMPACT_CONFIRMED,
                MissionState.STATE_DONE_HOLD,
                MissionState.STATE_PARKUR3_ABORT) and mode_ok:
            return 'SAFE_HOLD'
        if (self.state in (
                MissionState.STATE_PARKUR3_SEARCH,
                MissionState.STATE_PARKUR3_ALIGN,
                MissionState.STATE_PARKUR3_ATTACK,
                MissionState.STATE_PARKUR3_REACQUIRE,
                MissionState.STATE_PARKUR3_TERMINAL_ATTACK) and mode_ok and
                self.p3_motion_unblocked and
                self._age(self.last_p3_motion_status_time) <= 0.5):
            return 'P3_GUIDED_VELOCITY'
        return 'NONE'


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
