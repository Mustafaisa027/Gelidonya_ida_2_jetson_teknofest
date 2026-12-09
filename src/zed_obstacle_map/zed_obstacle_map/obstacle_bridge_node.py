import math
import struct
import json
from collections import OrderedDict

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool
from mavros_msgs.msg import State as MavrosState
from rclpy.qos import (
    qos_profile_sensor_data, QoSProfile, QoSReliabilityPolicy,
    QoSHistoryPolicy, QoSDurabilityPolicy)
from mission_interfaces.msg import MissionState, ObstacleFilterStatus


def production_output_allowed(enabled, mission_authority,
                              mission_state_fresh, mavros_fresh=True,
                              connected=True, operator_override=False):
    """P2 sensor authority; deliberately independent of actual FCU mode."""
    return bool(enabled and mission_authority and mission_state_fresh and
                mavros_fresh and connected and not operator_override)


def filtered_cloud_structure_valid(msg):
    """Accept a well-formed filtered cloud, including a valid empty CLEAR."""
    if not str(msg.header.frame_id).strip():
        return False
    fields = {field.name: field for field in msg.fields}
    if not all(name in fields for name in ('x', 'y', 'z')):
        return False
    if not all(
            int(fields[name].datatype) == 7 and int(fields[name].count) == 1
            for name in ('x', 'y', 'z')):
        return False
    if int(msg.height) <= 0 or int(msg.width) < 0 or int(msg.point_step) < 12:
        return False
    if int(msg.row_step) < int(msg.width) * int(msg.point_step):
        return False
    return len(msg.data) >= int(msg.row_step) * int(msg.height)


def frame_matches_coordinate_mode(frame_id, coordinate_mode):
    """Reject an obvious ROS/optical frame contract mismatch."""
    frame = str(frame_id).strip().lower()
    mode = str(coordinate_mode).strip().lower()
    if not frame or mode not in ('ros', 'optical'):
        return False
    return ('optical' in frame) if mode == 'optical' else ('optical' not in frame)


def p2_mission_obstacle_authority(state, flight_mode, operator_override):
    """Keep P2 sensing through GUIDED->HOLD, then stop on actual HOLD."""
    p2_driving = int(state) == MissionState.STATE_PARKUR2
    p2_stopping = (
        int(state) in (
            MissionState.STATE_PARKUR2_FINISH_DETECTED,
            MissionState.STATE_HOLD_OR_SAFE_PAUSE) and
        str(flight_mode).upper() != 'HOLD')
    return bool((p2_driving or p2_stopping) and not operator_override)


def dryrun_mavros_forward_allowed(force_active, forward_requested,
                                  mavros_fresh, connected, armed, mode,
                                  safe_mode='HOLD'):
    """Pure gate: observe FCU state, never command it."""
    return bool(force_active and forward_requested and mavros_fresh and
                connected and not armed and
                str(mode).upper() == str(safe_mode).upper())


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def classify_scan(source_valid, roi_point_count, sector_distances,
                  min_forward, percentile_ratio):
    """Classify a fresh callback without confusing clear and invalid frames."""
    if not source_valid:
        return ('INVALID_FAIL_CLOSED',
                [min_forward] * len(sector_distances))
    if int(roi_point_count) == 0:
        return 'CLEAR', [math.inf] * len(sector_distances)
    return 'REAL', [
        float(ObstacleBridgeNode.percentile(values, percentile_ratio))
        for values in sector_distances]


class StampJoin:
    """Bounded exact-stamp two-topic join with duplicate suppression."""

    def __init__(self, max_items=8, timeout_s=0.15):
        self.max_items = max(1, int(max_items))
        self.timeout_s = max(0.01, float(timeout_s))
        self.clouds = OrderedDict()
        self.statuses = OrderedDict()
        self.processed = OrderedDict()

    def _trim(self, mapping):
        while len(mapping) > self.max_items:
            mapping.popitem(last=False)

    def add_cloud(self, key, cloud, now_s):
        key = int(key)
        if key in self.processed or key in self.clouds:
            return None
        if key in self.statuses:
            status, _received = self.statuses.pop(key)
            self._mark_processed(key, now_s)
            return cloud, status
        self.clouds[key] = (cloud, float(now_s))
        self._trim(self.clouds)
        return None

    def add_status(self, key, status, now_s):
        key = int(key)
        if key in self.processed or key in self.statuses:
            return None
        if key in self.clouds:
            cloud, _received = self.clouds.pop(key)
            self._mark_processed(key, now_s)
            return cloud, status
        self.statuses[key] = (status, float(now_s))
        self._trim(self.statuses)
        return None

    def _mark_processed(self, key, now_s):
        self.processed[key] = float(now_s)
        self._trim(self.processed)

    def expire(self, now_s):
        """Return clouds whose matching health did not arrive in time."""
        now_s = float(now_s)
        expired = []
        for key, (cloud, received) in list(self.clouds.items()):
            if now_s - received > self.timeout_s:
                self.clouds.pop(key)
                self._mark_processed(key, now_s)
                expired.append(cloud)
        for key, (_status, received) in list(self.statuses.items()):
            if now_s - received > self.timeout_s:
                self.statuses.pop(key)
        return expired


class ObstacleBridgeNode(Node):
    """
    ZED2i PointCloud2 verisini ArduPilot BendyRuler icin LaserScan'e cevirir.

    Bu node yalnizca algilama koprusudur; karar veya kacis mantigi icermez.
    """

    def __init__(self):
        super().__init__('obstacle_bridge_node')

        self.declare_parameter(
            'cloud_topic',
            '/perception/filtered_obstacle_cloud'
        )
        self.declare_parameter('scan_topic', '/mavros/obstacle/send')

        # coordinate_mode:
        #
        # ros:
        #   forward = x
        #   lateral = y   -> sol pozitif
        #   height  = z
        #
        # optical:
        #   forward = z
        #   lateral = -x
        #     optical frame'de x sag oldugu icin sol pozitif yapmak adina -x
        #   height  = -y
        self.declare_parameter('coordinate_mode', 'ros')

        # Baslangic saha hedefi: local algilama 0.30 - 3.00 m.
        # Alt sinir ZED2i'nin guvenilir stereo derinlik baslangicina ve tekne
        # burnunun goruse girmemesine gore; ust sinir Parkur-2'de dubalar arasi
        # manevra mesafesine gore secildi. Daha uzagi BendyRuler'a bildirmek
        # gereksiz erken kacisa ve parkur disina cikmaya yol acar.
        self.declare_parameter('min_forward', 0.30)
        self.declare_parameter('max_range', 3.00)
        # Su yuzeyi filtresi. Yukseklik ekseni kamera mercegine goredir; asil
        # band pointcloud_filter_node'dadir. Burasi ondan DAR olmamalidir,
        # yoksa ust banda giren duba noktalarini ikinci kez keser.
        self.declare_parameter('min_height', -0.60)
        self.declare_parameter('max_height', 0.40)

        self.declare_parameter('fov_deg', 100.0)
        self.declare_parameter('sector_count', 40)
        self.declare_parameter('percentile_ratio', 0.10)

        self.declare_parameter('point_stride', 1)
        self.declare_parameter('scan_time', 0.10)
        self.declare_parameter('frame_id', 'task2_mavlink_body_frd')
        self.declare_parameter('obstacle_cloud_timeout_s', 0.75)
        self.declare_parameter('watchdog_rate_hz', 10.0)
        self.declare_parameter('mission_state_timeout_s', 0.75)
        self.declare_parameter('print_debug', True)
        self.declare_parameter('dry_run_force_active', False)
        self.declare_parameter('dry_run_forward_to_mavros', False)
        self.declare_parameter('dry_run_scan_topic', '/dryrun/obstacle_scan')
        self.declare_parameter(
            'dry_run_status_topic', '/dryrun/obstacle_status')
        self.declare_parameter('dry_run_safe_mode', 'HOLD')
        self.declare_parameter('mavros_state_timeout_s', 1.0)
        self.declare_parameter(
            'filter_status_topic', '/perception/filter_status')
        self.declare_parameter('filter_join_timeout_s', 0.15)
        self.declare_parameter('filter_join_max_items', 8)

        # start_enabled: tek basina calistirildiginda True kalir (davranis
        # degismez). mission_manager, Parkur-1'de bunu /obstacle_bridge/enable
        # servisiyle False yapar; Parkur-2'de True yapar. Boylece BendyRuler
        # sadece engelli parkurda beslenir.
        self.declare_parameter('start_enabled', True)

        self.cloud_topic = self.get_parameter('cloud_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.coordinate_mode = self.get_parameter('coordinate_mode').value

        self.min_forward = float(self.get_parameter('min_forward').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)

        self.fov_deg = float(self.get_parameter('fov_deg').value)
        self.sector_count = max(
            1,
            int(self.get_parameter('sector_count').value)
        )
        self.percentile_ratio = float(
            self.get_parameter('percentile_ratio').value
        )

        self.point_stride = max(
            1,
            int(self.get_parameter('point_stride').value)
        )
        self.scan_time = float(self.get_parameter('scan_time').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.print_debug = bool(self.get_parameter('print_debug').value)
        self.dry_run_force_active = bool(
            self.get_parameter('dry_run_force_active').value)
        self.dry_run_safe_mode = str(
            self.get_parameter('dry_run_safe_mode').value)
        self.mavros_state_timeout = max(
            0.1, float(self.get_parameter('mavros_state_timeout_s').value))
        self.enabled = bool(self.get_parameter('start_enabled').value)
        self.mission_obstacle_authority = False
        self.mission_operator_override = False
        self.last_mission_state_time = None
        self.cloud_timeout = max(
            0.1, float(self.get_parameter('obstacle_cloud_timeout_s').value))
        self.mission_state_timeout = max(
            0.1, float(self.get_parameter('mission_state_timeout_s').value))
        self.last_cloud_time = None
        self.stale_blocking = False
        self.last_mavros_state_time = None
        self.mavros_connected = False
        self.mavros_armed = False
        self.mavros_mode = ''
        self.filter_status = None
        self.last_filter_status_time = None
        self.last_scan_source = 'STALE_FAIL_CLOSED'
        self.filter_join = StampJoin(
            self.get_parameter('filter_join_max_items').value,
            self.get_parameter('filter_join_timeout_s').value)

        # mission_manager bu servisle Parkur-2 disinda BendyRuler beslemesini keser.
        self.enable_srv = self.create_service(
            SetBool,
            'obstacle_bridge/enable',
            self.enable_callback
        )
        state_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            MissionState, '/mission/state', self.mission_state_callback,
            state_qos)
        mavros_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE)
        self.create_subscription(
            MavrosState, '/mavros/state', self.mavros_state_callback,
            mavros_qos)
        self.create_subscription(
            ObstacleFilterStatus,
            str(self.get_parameter('filter_status_topic').value),
            self.filter_status_callback, 10)

        self.fov_rad = math.radians(self.fov_deg)
        self.angle_min_edge = -0.5 * self.fov_rad
        self.angle_max_edge = 0.5 * self.fov_rad
        self.sector_width = self.fov_rad / float(self.sector_count)

        # ZED point cloud'u BEST_EFFORT (sensor) QoS ile yayinlar. Aboneligi
        # de sensor QoS yapmazsak baglanti sessizce kurulmaz ve BendyRuler'a
        # veri gitmez (ros2-robotics skill: qos-mismatch). Dogrula:
        #   ros2 topic info /zed/zed_node/point_cloud/cloud_registered --verbose
        self.cloud_sub = self.create_subscription(
            PointCloud2,
            self.cloud_topic,
            self.cloud_callback,
            qos_profile_sensor_data
        )

        self.scan_pub = self.create_publisher(
            LaserScan,
            self.scan_topic,
            10
        )
        self.dryrun_scan_pub = self.create_publisher(
            LaserScan, str(self.get_parameter('dry_run_scan_topic').value), 10)
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter('dry_run_status_topic').value), 10)
        watchdog_rate = max(
            1.0, float(self.get_parameter('watchdog_rate_hz').value))
        self.create_timer(1.0 / watchdog_rate, self.watchdog_callback)

        self.debug_counter = 0
        self.forwarded_count = 0

        self.get_logger().info(f'Listening PointCloud2: {self.cloud_topic}')
        self.get_logger().info(f'Publishing LaserScan: {self.scan_topic}')
        self.get_logger().info(f'Coordinate mode: {self.coordinate_mode}')
        self.get_logger().info(
            'ROS mode expected: forward=x, lateral=y, height=z'
        )
        self.get_logger().info(
            'Optical mode expected: forward=z, lateral=-x, height=-y'
        )
        self.get_logger().info(
            f'FOV: {self.fov_deg:.1f} deg, sectors: {self.sector_count}, '
            f'range: {self.min_forward:.2f}-{self.max_range:.2f} m'
        )

    def read_points_xyz(self, cloud_msg):
        fields = {field.name: field.offset for field in cloud_msg.fields}

        if 'x' not in fields or 'y' not in fields or 'z' not in fields:
            self.get_logger().warn(
                'PointCloud2 does not contain x/y/z fields.'
            )
            return

        x_offset = fields['x']
        y_offset = fields['y']
        z_offset = fields['z']

        fmt = '>f' if cloud_msg.is_bigendian else '<f'
        point_step = cloud_msg.point_step
        data = cloud_msg.data
        step = point_step * self.point_stride

        for i in range(0, len(data), step):
            try:
                x = struct.unpack_from(fmt, data, i + x_offset)[0]
                y = struct.unpack_from(fmt, data, i + y_offset)[0]
                z = struct.unpack_from(fmt, data, i + z_offset)[0]
            except struct.error:
                continue

            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                yield x, y, z

    def convert_point(self, x, y, z):
        if self.coordinate_mode == 'optical':
            forward = z
            lateral = -x
            height = -y
        else:
            forward = x
            lateral = y
            height = z

        return forward, lateral, height

    @staticmethod
    def percentile(values, ratio):
        if not values:
            return math.inf

        values = sorted(values)
        ratio = max(0.0, min(1.0, ratio))
        index = int((len(values) - 1) * ratio)
        return values[index]

    def enable_callback(self, request, response):
        self.enabled = bool(request.data)
        self.last_cloud_time = None
        self.stale_blocking = False
        response.success = True
        response.message = f'obstacle_bridge enabled={self.enabled}'
        self.get_logger().info(response.message)
        return response

    def mission_state_callback(self, msg):
        self.last_mission_state_time = self.get_clock().now()
        self.mission_operator_override = bool(msg.operator_override)
        allowed = p2_mission_obstacle_authority(
            msg.state, msg.flight_mode, self.mission_operator_override)
        if allowed != self.mission_obstacle_authority:
            self.mission_obstacle_authority = allowed
            self.last_cloud_time = None
            self.stale_blocking = False

    def mavros_state_callback(self, msg):
        self.last_mavros_state_time = self.get_clock().now()
        self.mavros_connected = bool(msg.connected)
        self.mavros_armed = bool(msg.armed)
        self.mavros_mode = str(msg.mode)

    def filter_status_callback(self, msg):
        self.filter_status = msg
        self.last_filter_status_time = self.get_clock().now()
        pair = self.filter_join.add_status(
            stamp_ns(msg.header.stamp), msg,
            self.get_clock().now().nanoseconds / 1e9)
        if pair is not None:
            self._process_cloud(*pair)

    def authority_active(self):
        """Require both manager service intent and mission lifecycle scope."""
        return (self.dry_run_force_active or
                production_output_allowed(
                    self.enabled, self.mission_obstacle_authority,
                    self.mission_state_fresh(), self.mavros_state_fresh(),
                    self.mavros_connected, self.mission_operator_override))

    def _forward_requested(self):
        return bool(self.get_parameter('dry_run_forward_to_mavros').value)

    def mavros_state_fresh(self):
        if self.last_mavros_state_time is None:
            return False
        age = (self.get_clock().now() -
               self.last_mavros_state_time).nanoseconds / 1e9
        return 0.0 <= age <= self.mavros_state_timeout

    def mavros_forward_allowed(self):
        if self.dry_run_force_active:
            return dryrun_mavros_forward_allowed(
                True, self._forward_requested(), self.mavros_state_fresh(),
                self.mavros_connected, self.mavros_armed, self.mavros_mode,
                self.dry_run_safe_mode)
        return production_output_allowed(
            self.enabled, self.mission_obstacle_authority,
            self.mission_state_fresh(), self.mavros_state_fresh(),
            self.mavros_connected, self.mission_operator_override)

    def mission_state_fresh(self):
        if self.last_mission_state_time is None:
            return False
        age = (self.get_clock().now() -
               self.last_mission_state_time).nanoseconds / 1e9
        return 0.0 <= age <= self.mission_state_timeout

    def cloud_callback(self, msg):
        # Parkur-2 disinda BendyRuler'a veri gonderme (mission_manager kontrolu).
        if not self.authority_active():
            return
        self.last_cloud_time = self.get_clock().now()
        self.stale_blocking = False
        # Filter status is diagnostic evidence, not transport authority.  The
        # old exact-stamp join could continuously drop live clouds whenever the
        # diagnostic arrived late or out of order.  Process every structurally
        # valid cloud immediately and attach status only when already present.
        key = stamp_ns(msg.header.stamp)
        status_entry = self.filter_join.statuses.pop(key, None)
        status = status_entry[0] if status_entry is not None else None
        self._process_cloud(msg, status)
        if int(msg.width) == 0 and status is None:
            # An empty filtered cloud needs its health record to distinguish a
            # genuine CLEAR from malformed upstream input.  Publish fail-closed
            # now, then publish CLEAR when the delayed diagnostic arrives.
            self.filter_join.add_cloud(
                key, msg, self.last_cloud_time.nanoseconds / 1e9)

    def _process_cloud(self, msg, status):
        if not self.authority_active():
            return

        sector_distances = [[] for _ in range(self.sector_count)]
        input_total = 0
        roi_total = 0
        fov_total = 0

        for x, y, z in self.read_points_xyz(msg):
            input_total += 1
            forward, lateral, height = self.convert_point(x, y, z)

            if forward < self.min_forward:
                continue

            if height < self.min_height or height > self.max_height:
                continue

            distance = math.sqrt(forward * forward + lateral * lateral)

            if distance > self.max_range:
                continue

            roi_total += 1
            angle = math.atan2(-lateral, forward)

            if angle < self.angle_min_edge or angle >= self.angle_max_edge:
                continue

            sector_index = int(
                (angle - self.angle_min_edge) / self.sector_width
            )
            sector_index = max(0, min(sector_index, self.sector_count - 1))
            sector_distances[sector_index].append(distance)
            fov_total += 1

        scan_msg = LaserScan()
        scan_msg.header = msg.header

        if self.frame_id:
            scan_msg.header.frame_id = self.frame_id

        # Ranges sektor merkezlerini temsil eder.
        scan_msg.angle_increment = self.sector_width
        scan_msg.angle_min = self.angle_min_edge + 0.5 * self.sector_width
        scan_msg.angle_max = (
            scan_msg.angle_min +
            scan_msg.angle_increment * float(self.sector_count - 1)
        )
        scan_msg.time_increment = 0.0
        scan_msg.scan_time = self.scan_time
        scan_msg.range_min = self.min_forward
        scan_msg.range_max = self.max_range
        status_matches = bool(
            status is not None and
            stamp_ns(status.header.stamp) == stamp_ns(msg.header.stamp))
        source_valid = bool(
            filtered_cloud_structure_valid(msg) and
            frame_matches_coordinate_mode(
                msg.header.frame_id, self.coordinate_mode) and
            (int(msg.width) > 0 or
             (status_matches and status.source_frame_valid)))
        if status_matches and not status.source_frame_valid:
            source_valid = False
        scan_source, scan_msg.ranges = classify_scan(
            source_valid,
            (int(status.roi_point_count) if status_matches
             else int(msg.width)),
            sector_distances, self.min_forward, self.percentile_ratio)
        scan_msg.intensities = []

        self._publish_scan(scan_msg, scan_source, source_valid, status)

        self.debug_counter += 1

        if self.print_debug and self.debug_counter % 10 == 0:
            occupied = sum(
                1 for value in scan_msg.ranges if math.isfinite(value)
            )
            nearest = min(scan_msg.ranges) if occupied else math.inf
            nearest_text = (
                f'{nearest:.2f}' if math.isfinite(nearest) else 'inf'
            )

            # X7'ye gercekten OBSTACLE_DISTANCE gidip gitmedigi tek satirda
            # gorunur: MAVROS=True + SENT sayaci artiyorsa zincir tamdir.
            self.get_logger().info(
                f'ROI:{roi_total} FOV:{fov_total} '
                f'OCC:{occupied}/{self.sector_count} NEAREST:{nearest_text} '
                f'SRC:{scan_source} MAVROS:{self.mavros_forward_allowed()} '
                f'SENT:{self.forwarded_count} -> {self.scan_topic}'
            )

    def _publish_scan(self, scan, scan_source, source_valid=False, status=None):
        self.last_scan_source = scan_source
        if self.dry_run_force_active:
            self.dryrun_scan_pub.publish(scan)
        if self.mavros_forward_allowed():
            self.scan_pub.publish(scan)
            self.forwarded_count += 1
            if self.forwarded_count == 1:
                self.get_logger().info(
                    f'ILK OBSTACLE_DISTANCE gonderildi -> {self.scan_topic} '
                    '(mavros obstacle_distance plugin X7 e iletir)')
        self._publish_status(scan_source, source_valid, status)

    def _publish_status(self, scan_source, source_valid=False, status=None):
        upstream_fresh = bool(
            self.last_filter_status_time is not None and
            0.0 <= (self.get_clock().now() -
                    self.last_filter_status_time).nanoseconds / 1e9 <=
            self.cloud_timeout)
        filtered_fresh = bool(
            self.last_cloud_time is not None and
            0.0 <= (self.get_clock().now() -
                    self.last_cloud_time).nanoseconds / 1e9 <=
            self.cloud_timeout)
        payload = {
            'dry_run_force_active': self.dry_run_force_active,
            'dry_run_forward_to_mavros': self._forward_requested(),
            'mavros_forward_allowed': self.mavros_forward_allowed(),
            'upstream_cloud_fresh': upstream_fresh,
            'source_frame_valid': bool(source_valid),
            'filtered_cloud_fresh': filtered_fresh,
            'input_point_count': int(status.input_point_count) if status else 0,
            'roi_point_count': int(status.roi_point_count) if status else 0,
            'output_point_count': int(status.output_point_count) if status else 0,
            'scan_source': scan_source,
        }
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def watchdog_callback(self):
        """
        Publish a close all-direction barrier when an enabled cloud is stale.

        Silence is unsafe because the FCU proximity database may retain the last
        observation.  A finite close barrier is an explicit fail-closed signal:
        BendyRuler has no falsely advertised clear direction.  This node never
        sends mode, steering or velocity commands.
        """
        # Outside P2 lifecycle silence is mandatory.  Inside P2, stale manager
        # heartbeat is treated like stale perception and produces a barrier.
        if not self.authority_active():
            return
        now_s = self.get_clock().now().nanoseconds / 1e9
        for cloud in self.filter_join.expire(now_s):
            self._process_cloud(cloud, None)
        age = (
            math.inf
            if ((not self.dry_run_force_active and
                 not self.mission_state_fresh()) or
                self.last_cloud_time is None)
            else (self.get_clock().now() -
                  self.last_cloud_time).nanoseconds / 1e9)
        if age <= self.cloud_timeout:
            return
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.frame_id
        scan.angle_increment = self.sector_width
        scan.angle_min = self.angle_min_edge + 0.5 * self.sector_width
        scan.angle_max = scan.angle_min + scan.angle_increment * (
            self.sector_count - 1)
        scan.scan_time = 1.0 / max(
            1.0, float(self.get_parameter('watchdog_rate_hz').value))
        scan.range_min = self.min_forward
        scan.range_max = self.max_range
        scan.ranges = [self.min_forward] * self.sector_count
        self._publish_scan(scan, 'STALE_FAIL_CLOSED')
        if not self.stale_blocking:
            self.stale_blocking = True
            self.get_logger().error(
                f'Obstacle cloud stale ({age:.2f}s); fail-closed barrier active')


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
