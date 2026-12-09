"""Pure calculations for read-only Parkur-3 FCU diagnostics."""

from dataclasses import dataclass
import math
import struct


def finite_float(value):
    value = float(value)
    return value if math.isfinite(value) else None


def normalize_heading_deg(value):
    value = finite_float(value)
    return None if value is None else value % 360.0


def extract_forward_speed(msg):
    """MAVROS velocity_body is base_link; +linear.x is body forward."""
    return finite_float(msg.twist.linear.x)


def extract_odom_forward_speed(msg):
    """Odometry twist uses child_frame_id; preserve its signed forward x."""
    try:
        return finite_float(msg.twist.twist.linear.x)
    except (AttributeError, TypeError, ValueError):
        return None


def payload64_little_endian_bytes(payload64, payload_len):
    """Reconstruct exactly msg.len MAVLink payload bytes from uint64 words."""
    try:
        payload_len = int(payload_len)
        words = tuple(int(word) for word in payload64)
    except (TypeError, ValueError, OverflowError):
        return None
    if payload_len < 0 or payload_len > 255:
        return None
    if len(words) < (payload_len + 7) // 8:
        return None
    if any(word < 0 or word > 0xffffffffffffffff for word in words):
        return None
    data = b''.join(struct.pack('<Q', word) for word in words)
    return data[:payload_len]


@dataclass(frozen=True)
class GlobalPositionIntSample:
    speed_mps: float
    latitude_deg: float
    longitude_deg: float


def decode_global_position_int_fields(msg):
    """Decode generated-dialect GLOBAL_POSITION_INT fields."""
    try:
        if int(msg.msgid) != 33 or int(msg.magic) != 253 or int(msg.len) != 28:
            return None
        data = payload64_little_endian_bytes(msg.payload64, msg.len)
        if data is None or len(data) != 28:
            return None
        # MAVLink common.xml generated layout: uint32, 4*int32,
        # vx/vy/vz int16 cm/s, hdg uint16. We consume only horizontal speed.
        (_time_boot_ms, _lat, _lon, _alt, _relative_alt,
         vx, vy, _vz, _hdg) = struct.unpack('<IiiiihhhH', data)
        latitude = float(_lat) / 1e7
        longitude = float(_lon) / 1e7
        speed = math.hypot(float(vx), float(vy)) / 100.0
        if not (math.isfinite(speed) and -90.0 <= latitude <= 90.0 and
                -180.0 <= longitude <= 180.0 and
                not (latitude == 0.0 and longitude == 0.0)):
            return None
        return GlobalPositionIntSample(speed, latitude, longitude)
    except (AttributeError, TypeError, ValueError, struct.error, OverflowError):
        return None


def decode_global_position_int(msg):
    """Backward-compatible ground-speed decoder."""
    sample = decode_global_position_int_fields(msg)
    return sample.speed_mps if sample is not None else None


@dataclass(frozen=True)
class GpsQualitySample:
    fix_type: int
    eph: float | None
    horizontal_accuracy_m: float | None


def decode_gps_raw_int(msg, eph_uere_m=1.0):
    """Decode GPS_RAW_INT core and optional h_acc using MAVLink2 zero padding."""
    try:
        length = int(msg.len)
        if int(msg.msgid) != 24 or int(msg.magic) != 253 or not 30 <= length <= 52:
            return None
        data = payload64_little_endian_bytes(msg.payload64, length)
        if data is None:
            return None
        padded = data.ljust(52, b'\0')
        (_time, _lat, _lon, _alt, eph_raw, _epv, _vel, _cog,
         fix_type, _satellites) = struct.unpack('<QiiiHHHHBB', padded[:30])
        eph = None if eph_raw == 0xffff else float(eph_raw) / 100.0
        h_acc_raw = struct.unpack_from('<I', padded, 34)[0] if length >= 38 else 0
        h_acc = (float(h_acc_raw) / 1000.0
                 if h_acc_raw not in (0, 0xffffffff) else None)
        if h_acc is None and eph is not None:
            h_acc = eph * max(0.0, float(eph_uere_m))
        return GpsQualitySample(int(fix_type), eph, h_acc)
    except (AttributeError, TypeError, ValueError, struct.error, OverflowError):
        return None


def relative_ground_distance_m(first, second):
    """Numerically stable local tangent-plane distance for short GPS legs."""
    try:
        lat1, lon1 = map(math.radians, map(float, first))
        lat2, lon2 = map(math.radians, map(float, second))
    except (TypeError, ValueError, OverflowError):
        return math.inf
    if not all(math.isfinite(v) for v in (lat1, lon1, lat2, lon2)):
        return math.inf
    mean_lat = 0.5 * (lat1 + lat2)
    north = (lat2 - lat1) * 6371008.8
    east = (lon2 - lon1) * math.cos(mean_lat) * 6371008.8
    return math.hypot(north, east)


def gps_position_jump_valid(previous, current, max_jump_m):
    if previous is None:
        return True
    distance = relative_ground_distance_m(previous, current)
    return bool(math.isfinite(distance) and
                distance <= max(0.0, float(max_jump_m)))


def gps_position_quality_valid(quality, ekf, gps_fresh, position_fresh,
                               outdoor_validated, max_eph,
                               max_horizontal_accuracy_m):
    if quality is None or ekf is None:
        return False
    return bool(
        gps_fresh and position_fresh and outdoor_validated and
        quality.fix_type >= 3 and quality.eph is not None and
        quality.eph <= max_eph and quality.horizontal_accuracy_m is not None and
        0.0 < quality.horizontal_accuracy_m <= max_horizontal_accuracy_m and
        ekf.estimator_health_available and ekf.estimator_health_fresh and
        ekf.estimator_healthy)


@dataclass(frozen=True)
class VelocitySelection:
    speed_mps: float | None = None
    received_at_s: float | None = None
    source: str = 'NONE'
    frame_id: str = ''


def select_velocity(now_s, timeout_s, local_body, local_odom, global_position):
    """Prefer fresh local feedback, then FCU GLOBAL_POSITION_INT ground speed."""
    for sample in (local_body, local_odom, global_position):
        if sample is None or finite_float(sample.speed_mps) is None:
            continue
        if sample_fresh(sample.received_at_s, now_s, timeout_s)[0]:
            return sample
    return VelocitySelection()


def extract_yaw_rate(msg):
    """IMU base_link +Z angular velocity; positive is ROS left/CCW."""
    return finite_float(msg.angular_velocity.z)


@dataclass(frozen=True)
class FeedbackComparison:
    forward_error_mps: float = 0.0
    yaw_rate_error_rps: float = 0.0


def compare_desired_actual(desired_forward, actual_forward,
                           desired_yaw, actual_yaw):
    values = tuple(finite_float(value) for value in (
        desired_forward, actual_forward, desired_yaw, actual_yaw))
    if any(value is None for value in values):
        return None
    return FeedbackComparison(
        forward_error_mps=values[0] - values[1],
        yaw_rate_error_rps=values[2] - values[3])


def sample_fresh(received_at_s, now_s, timeout_s):
    if received_at_s is None:
        return False, math.inf
    age = max(0.0, float(now_s) - float(received_at_s))
    return age <= max(0.0, float(timeout_s)), age


def extract_local_xy(message):
    """Return finite local-EKF planar position from nav_msgs/Odometry."""
    try:
        values = (float(message.pose.pose.position.x),
                  float(message.pose.pose.position.y))
    except (AttributeError, TypeError, ValueError):
        return None
    return values if all(math.isfinite(value) for value in values) else None


@dataclass(frozen=True)
class ImpactMotionEvidence:
    detected: bool = False
    reason: str = ''


class ImpactMotionEvidenceTracker:
    """Confirm contact-like motion; perception/terminal gating stays upstream."""

    def __init__(self, command_min_mps=0.08, moving_min_mps=0.08,
                 stopped_max_mps=0.035, velocity_drop_min_mps=0.06,
                 deceleration_threshold_mps2=-0.50, confirm_samples=2):
        self.command_min = max(0.0, float(command_min_mps))
        self.moving_min = max(0.0, float(moving_min_mps))
        self.stopped_max = max(0.0, float(stopped_max_mps))
        self.drop_min = max(0.0, float(velocity_drop_min_mps))
        self.decel_threshold = float(deceleration_threshold_mps2)
        self.confirm_samples = max(1, int(confirm_samples))
        self.peak_forward = 0.0
        self.candidate_count = 0

    def reset(self):
        self.peak_forward = 0.0
        self.candidate_count = 0

    def update(self, commanded_forward, actual_forward, acceleration):
        values = (commanded_forward, actual_forward, acceleration)
        if not all(value is not None and math.isfinite(float(value))
                   for value in values):
            self.candidate_count = 0
            return ImpactMotionEvidence(reason='motion_feedback_invalid')
        commanded = float(commanded_forward)
        actual = max(0.0, float(actual_forward))
        accel = float(acceleration)
        if commanded < self.command_min:
            self.reset()
            return ImpactMotionEvidence(reason='forward_command_inactive')
        self.peak_forward = max(self.peak_forward, actual)
        moving_seen = self.peak_forward >= self.moving_min
        drop = self.peak_forward - actual
        stalled = actual <= self.stopped_max and drop >= self.drop_min
        decelerating = accel <= self.decel_threshold
        candidate = moving_seen and stalled and decelerating
        self.candidate_count = self.candidate_count + 1 if candidate else 0
        if self.candidate_count >= self.confirm_samples:
            return ImpactMotionEvidence(True, 'velocity_drop_and_deceleration')
        reason = ('impact_motion_confirming' if candidate else
                  'impact_motion_not_observed')
        return ImpactMotionEvidence(False, reason)
