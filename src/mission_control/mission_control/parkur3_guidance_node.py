#!/usr/bin/env python3
"""Parkur 3 renk/bbox/yaw debug dugumu.

Bu dugum yalnizca algilama ve diagnostik topicleri yayinlar. MAVROS setpoint,
mod servisi, RC override veya servo/motor komut arayuzu olusturmaz.
"""

import math
import re
from collections import deque
from dataclasses import dataclass
from itertools import combinations

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)

from mavros_msgs.msg import State as MavrosState
from mission_interfaces.msg import (
    MissionState,
    Parkur3FcuFeedback,
    Parkur3GuidanceStatus,
    Parkur3SelectedDetection,
    Servo8ColorStatus,
    TargetColor,
)
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, Header, String

from .common import COMMAND_QOS, SENSOR_QOS, STATE_QOS
from .parkur3_state_machine import DiagnosticP3Lifecycle, Parkur3StateMachine


DETECTION_RE = re.compile(
    r'class=(?P<class_name>[^,|]+),\s*'
    r'conf=(?P<confidence>[0-9]*\.?[0-9]+),\s*'
    r'bbox=\(\s*(?P<x1>-?[0-9]*\.?[0-9]+)\s*,\s*'
    r'(?P<y1>-?[0-9]*\.?[0-9]+)\s*,\s*'
    r'(?P<x2>-?[0-9]*\.?[0-9]+)\s*,\s*'
    r'(?P<y2>-?[0-9]*\.?[0-9]+)\s*\)'
)

COLOR_NAMES = {
    TargetColor.UNKNOWN: 'unknown',
    TargetColor.RED: 'red',
    TargetColor.GREEN: 'green',
    TargetColor.BLACK: 'black',
}


def p3_guidance_compute_required(mission_state, simulate_p3_active=False):
    """Return whether image/depth guidance compute is currently owned."""
    return bool(simulate_p3_active or int(mission_state) in (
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
    ))


@dataclass
class Detection:
    class_name: str
    confidence: float
    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def center_x(self):
        return (self.x1 + self.x2) / 2.0

    @property
    def center_y(self):
        return (self.y1 + self.y2) / 2.0

    @property
    def area(self):
        return max(0.0, self.x2 - self.x1) * max(0.0, self.y2 - self.y1)


@dataclass
class DepthEstimate:
    valid: bool = False
    distance_m: float = -1.0
    raw_distance_m: float = -1.0
    valid_ratio: float = 0.0
    sample_count: int = 0


@dataclass
class DepthFrame:
    stamp_ns: int
    image: object
    message: object
    encoding: str
    frame_id: str
    width: int
    height: int


@dataclass
class DetectionStampPair:
    payload: str
    header: object
    stamp_ns: int


class DetectionStampMatcher:
    """Bounded FIFO join for separate detection and source-stamp topics."""

    def __init__(self, max_items=8, timeout_s=0.25,
                 duplicate_window_s=0.02):
        self.max_items = max(1, int(max_items))
        self.timeout_s = max(0.01, float(timeout_s))
        self.duplicate_window_s = max(0.0, float(duplicate_window_s))
        self.pending_detections = deque(maxlen=self.max_items)
        self.pending_stamps = deque(maxlen=self.max_items)
        self.seen_stamps = deque(maxlen=self.max_items * 4)
        self.seen_stamp_set = set()
        self.last_consumed_stamp_ns = 0
        self.last_matched_payload = None
        self.last_match_time_s = -math.inf

    def _remember_stamp(self, stamp_ns):
        if len(self.seen_stamps) == self.seen_stamps.maxlen:
            self.seen_stamp_set.discard(self.seen_stamps[0])
        self.seen_stamps.append(stamp_ns)
        self.seen_stamp_set.add(stamp_ns)

    def expire(self, now_s):
        now_s = float(now_s)
        while (self.pending_detections and
               now_s - self.pending_detections[0][0] > self.timeout_s):
            self.pending_detections.popleft()
        while (self.pending_stamps and
               now_s - self.pending_stamps[0][0] > self.timeout_s):
            self.pending_stamps.popleft()

    def _match(self, now_s):
        self.expire(now_s)
        if not self.pending_detections or not self.pending_stamps:
            return None
        _detection_time, payload = self.pending_detections.popleft()
        _stamp_time, stamp_ns, header = self.pending_stamps.popleft()
        self.last_consumed_stamp_ns = max(
            self.last_consumed_stamp_ns, stamp_ns)
        self.last_matched_payload = payload
        self.last_match_time_s = float(now_s)
        return DetectionStampPair(payload, header, stamp_ns)

    def add_detection(self, payload, now_s):
        self.expire(now_s)
        now_s = float(now_s)
        payload = str(payload)
        if (payload == self.last_matched_payload and
                now_s - self.last_match_time_s <= self.duplicate_window_s):
            return None
        self.pending_detections.append((now_s, payload))
        return self._match(now_s)

    def add_stamp(self, stamp_ns, header, now_s):
        stamp_ns = int(stamp_ns)
        self.expire(now_s)
        if (stamp_ns <= 0 or stamp_ns <= self.last_consumed_stamp_ns or
                stamp_ns in self.seen_stamp_set):
            return None
        self._remember_stamp(stamp_ns)
        self.pending_stamps.append((float(now_s), stamp_ns, header))
        return self._match(now_s)


class FreshnessGrace:
    """Debounce a stale signal while preserving a bounded fail-safe."""

    def __init__(self, grace_s):
        self.grace_s = max(0.0, float(grace_s))
        self.stale_since_s = None
        self.seen_fresh = False

    def update(self, fresh, now_s):
        now_s = float(now_s)
        if fresh:
            self.seen_fresh = True
            self.stale_since_s = None
            return True, 0.0
        if not self.seen_fresh:
            return False, 0.0
        if self.stale_since_s is None:
            self.stale_since_s = now_s
        elapsed = max(0.0, now_s - self.stale_since_s)
        return elapsed <= self.grace_s, elapsed


def hsv_heartbeat_is_fresh(receipt_age_s, frame_age_s, timeout_s,
                           detection_fresh=False):
    """Detector-alive evidence, independent from target existence."""
    timeout_s = max(0.0, float(timeout_s))
    heartbeat_fresh = (
        math.isfinite(receipt_age_s) and 0.0 <= receipt_age_s <= timeout_s and
        math.isfinite(frame_age_s) and 0.0 <= frame_age_s <= timeout_s)
    # A matched, source-fresh detection pair necessarily proves that the same
    # processed-frame heartbeat arrived; avoid contradictory status in-cycle.
    return bool(heartbeat_fresh or detection_fresh)


@dataclass
class ConfirmationSample:
    stamp_s: float
    depth_stamp_s: float
    detection: Detection
    distance_m: float


@dataclass
class ConfirmationStatus:
    state: str = 'TARGET_LOST'
    confirmed: bool = False
    count: int = 0
    miss_count: int = 0
    depth_consistent: bool = False
    depth_median_m: float = -1.0
    depth_spread_m: float = -1.0
    depth_spread_ratio: float = -1.0
    last_iou: float = -1.0
    center_delta: float = -1.0
    loss_reason: str = ''
    lock_maintenance_valid: bool = True


def bbox_iou(first, second):
    ix1 = max(first.x1, second.x1)
    iy1 = max(first.y1, second.y1)
    ix2 = min(first.x2, second.x2)
    iy2 = min(first.y2, second.y2)
    intersection = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    union = first.area + second.area - intersection
    return intersection / union if union > 0.0 else 0.0


def bbox_match_metrics(first, second):
    """Return IoU, normalized center displacement and symmetric size ratio."""
    iou = bbox_iou(first, second)
    distance = math.hypot(
        first.center_x - second.center_x,
        first.center_y - second.center_y)
    first_diag = math.hypot(first.x2 - first.x1, first.y2 - first.y1)
    second_diag = math.hypot(second.x2 - second.x1, second.y2 - second.y1)
    normalizer = max(1.0, (first_diag + second_diag) / 2.0)
    center_delta = distance / normalizer
    smaller = min(first.area, second.area)
    size_ratio = max(first.area, second.area) / smaller if smaller > 0.0 else math.inf
    return iou, center_delta, size_ratio


def depth_consistency(values, max_spread_m, max_spread_ratio):
    finite = [float(value) for value in values
              if math.isfinite(value) and value > 0.0]
    if len(finite) < 3:
        return False, -1.0, -1.0, -1.0
    median = float(np.median(np.asarray(finite, dtype=np.float32)))
    spread = max(finite) - min(finite)
    ratio = spread / median if median > 0.0 else math.inf
    consistent = (
        spread <= max(0.0, float(max_spread_m)) and
        ratio <= max(0.0, float(max_spread_ratio)))
    return consistent, median, spread, ratio


class TargetConfirmationTracker:
    """Pure identity/depth confirmation state; never publishes commands."""

    def __init__(
            self, required_count=3, window_s=2.0, max_gap_s=0.8,
            reacquire_grace_s=1.0, min_iou=0.10,
            max_center_delta=0.35, max_size_ratio=2.50,
            max_depth_spread_m=0.60, max_depth_spread_ratio=0.20):
        self.required_count = max(3, int(required_count))
        self.window_s = max(0.1, float(window_s))
        self.max_gap_s = max(0.05, float(max_gap_s))
        self.reacquire_grace_s = max(0.0, float(reacquire_grace_s))
        self.min_iou = max(0.0, float(min_iou))
        self.max_center_delta = max(0.0, float(max_center_delta))
        self.max_size_ratio = max(1.0, float(max_size_ratio))
        self.max_depth_spread_m = max(0.0, float(max_depth_spread_m))
        self.max_depth_spread_ratio = max(0.0, float(max_depth_spread_ratio))
        self.samples = deque(maxlen=max(4, self.required_count))
        self.confirmed = False
        self.miss_count = 0
        self.last_seen_s = None
        self.last_iou = -1.0
        self.center_delta = -1.0
        self.loss_reason = ''
        self.locked_detection = None
        self.discontinuity_since_s = None

    def set_required_count(self, required_count, reason='count_changed'):
        """Renk bazli esigi onceki confirmation history'sini tasimadan uygula."""
        required_count = max(3, int(required_count))
        if required_count == self.required_count:
            return
        self.required_count = required_count
        self.samples = deque(maxlen=max(4, self.required_count))
        self.confirmed = False
        self.miss_count = 0
        self.last_seen_s = None
        self.last_iou = -1.0
        self.center_delta = -1.0
        self.loss_reason = reason
        self.locked_detection = None
        self.discontinuity_since_s = None

    def clear(self, reason=''):
        self.samples.clear()
        self.confirmed = False
        self.miss_count = 0
        self.last_seen_s = None
        self.last_iou = -1.0
        self.center_delta = -1.0
        self.loss_reason = reason
        self.locked_detection = None
        self.discontinuity_since_s = None

    def _matching(self, detection):
        if not self.samples:
            return True
        previous = self.samples[-1].detection
        if canonical_class(previous.class_name) != canonical_class(detection.class_name):
            return False
        iou, center_delta, size_ratio = bbox_match_metrics(previous, detection)
        self.last_iou = iou
        self.center_delta = center_delta
        return (
            size_ratio <= self.max_size_ratio and
            (iou >= self.min_iou or center_delta <= self.max_center_delta))

    def _lock_maintenance_matching(self, detection):
        """Maintain an acquired identity without re-running acquisition.

        Approach naturally changes bbox area quickly.  Once strict initial
        confirmation has succeeded, same-class spatial continuity is the
        identity contract; bbox scale remains diagnostic, not an immediate
        lock reset.
        """
        previous = self.locked_detection
        if previous is None:
            return True
        if canonical_class(previous.class_name) != canonical_class(
                detection.class_name):
            return False
        iou, center_delta, _size_ratio = bbox_match_metrics(
            previous, detection)
        self.last_iou = iou
        self.center_delta = center_delta
        return iou >= self.min_iou or center_delta <= self.max_center_delta

    def _same_locked_class(self, detection):
        return bool(
            self.locked_detection is not None and detection is not None and
            canonical_class(self.locked_detection.class_name) ==
            canonical_class(detection.class_name))

    def maintain_visual(self, detection, stamp_s):
        """Update a confirmed visual lock when depth is briefly unavailable."""
        stamp_s = float(stamp_s)
        if not self.confirmed:
            return self.miss(stamp_s, 'depth_invalid')
        if detection is None or stamp_s <= 0.0:
            return self.miss(stamp_s, 'invalid_detection')
        if not self._same_locked_class(detection):
            self.clear('wrong_class')
            return self.status(stamp_s)
        if not self._lock_maintenance_matching(detection):
            if self.discontinuity_since_s is None:
                self.discontinuity_since_s = stamp_s
            self.last_seen_s = stamp_s
            self.miss_count += 1
            self.loss_reason = 'lock_geometry_discontinuity'
            if stamp_s - self.discontinuity_since_s > self.reacquire_grace_s:
                self.clear('lock_discontinuity_timeout')
            return self.status(stamp_s)
        self.locked_detection = detection
        self.discontinuity_since_s = None
        self.last_seen_s = stamp_s
        self.miss_count = 0
        self.loss_reason = ''
        return self.status(stamp_s)

    def observe(self, detection, distance_m, stamp_s, depth_stamp_s=None):
        stamp_s = float(stamp_s)
        depth_stamp_s = float(
            stamp_s if depth_stamp_s is None else depth_stamp_s)
        if (detection is None or not math.isfinite(distance_m) or
                distance_m <= 0.0 or stamp_s <= 0.0 or depth_stamp_s <= 0.0):
            return self.miss(stamp_s, 'invalid_detection_or_depth')

        if self.samples and depth_stamp_s == self.samples[-1].depth_stamp_s:
            return self.maintain_visual(detection, stamp_s)

        if self.samples:
            gap = stamp_s - self.samples[-1].stamp_s
            age = stamp_s - self.samples[0].stamp_s
            if gap <= 0.0:
                return self.status(stamp_s)
            if (not self.confirmed and
                    (gap > self.max_gap_s or age > self.window_s)):
                self.clear('confirmation_window_expired')

        if self.confirmed:
            if not self._same_locked_class(detection):
                self.clear('wrong_class')
                return self.status(stamp_s)
            if not self._lock_maintenance_matching(detection):
                if self.discontinuity_since_s is None:
                    self.discontinuity_since_s = stamp_s
                self.last_seen_s = stamp_s
                self.miss_count += 1
                self.loss_reason = 'lock_geometry_discontinuity'
                if (stamp_s - self.discontinuity_since_s >
                        self.reacquire_grace_s):
                    current = ConfirmationSample(
                        stamp_s, depth_stamp_s, detection, distance_m)
                    self.clear('lock_discontinuity_timeout')
                    self.samples.append(current)
                    self.last_seen_s = stamp_s
                return self.status(stamp_s)
            self.locked_detection = detection
            self.discontinuity_since_s = None

        if not self.confirmed and not self._matching(detection):
            self.samples.clear()
            self.confirmed = False
            self.loss_reason = 'candidate_geometry_changed'

        self.samples.append(ConfirmationSample(
            stamp_s, depth_stamp_s, detection, distance_m))
        self.last_seen_s = stamp_s
        self.miss_count = 0

        if self.confirmed:
            # Confirm sonrasinda toplam history yasi degil, ardısik gap ve son
            # uc farkli depth ornegi belirleyicidir. Boylece sabit hedef kayan
            # bir uc-ornek penceresiyle confirmed kalir.
            recent = list(self.samples)[-self.required_count:]
            consistent = depth_consistency(
                [sample.distance_m for sample in recent],
                self.max_depth_spread_m, self.max_depth_spread_ratio)[0]
            if consistent:
                self.samples = deque(
                    recent, maxlen=max(4, self.required_count))
                self.loss_reason = ''
                return self.status(stamp_s)

            # Depth confidence is a motion gate, not visual identity.  Keep
            # the acquired visual lock while the sliding depth window settles;
            # production forward motion receives depth_valid=False below.
            self.samples = deque(
                recent, maxlen=max(4, self.required_count))
            self.loss_reason = 'depth_inconsistent'
            return self.status(stamp_s)

        if len(self.samples) >= self.required_count:
            candidates = list(combinations(self.samples, self.required_count))
            consistent_groups = []
            for group in candidates:
                metrics = depth_consistency(
                    [sample.distance_m for sample in group],
                    self.max_depth_spread_m, self.max_depth_spread_ratio)
                if metrics[0]:
                    consistent_groups.append((metrics[2], group))
            if consistent_groups:
                # En kucuk mutlak yayilima sahip uc ayri depth olcumunu koru.
                _spread, best_group = min(
                    consistent_groups, key=lambda item: item[0])
                self.samples = deque(
                    best_group, maxlen=max(4, self.required_count))
                self.confirmed = True
                self.locked_detection = self.samples[-1].detection
                self.discontinuity_since_s = None
                self.loss_reason = ''
            else:
                # Bir outlier tum kimligi kabul ettirmesin; dorduncu olcumu bekle.
                self.confirmed = False
                self.loss_reason = 'depth_inconsistent'
                while len(self.samples) > self.required_count:
                    self.samples.popleft()
        return self.status(stamp_s)

    def miss(self, now_s, reason='no_detection'):
        self.miss_count += 1
        self.loss_reason = reason
        return self.status(now_s)

    def status(self, now_s):
        now_s = float(now_s)
        if self.last_seen_s is not None and now_s - self.last_seen_s > self.reacquire_grace_s:
            self.clear('reacquire_timeout')
        samples = list(self.samples)
        depths = [sample.distance_m for sample in samples[-self.required_count:]]
        consistent, median, spread, ratio = depth_consistency(
            depths, self.max_depth_spread_m, self.max_depth_spread_ratio)
        count = len(samples)
        if self.last_seen_s is None:
            state = 'TARGET_LOST'
        elif self.miss_count > 0:
            state = 'TARGET_TEMPORARILY_LOST'
        elif self.confirmed:
            state = 'TARGET_CONFIRMED'
        else:
            state = f'TARGET_CANDIDATE_{min(count, self.required_count - 1)}'
        return ConfirmationStatus(
            state=state, confirmed=self.confirmed,
            count=count, miss_count=self.miss_count,
            depth_consistent=consistent, depth_median_m=median,
            depth_spread_m=spread, depth_spread_ratio=ratio,
            last_iou=self.last_iou, center_delta=self.center_delta,
            loss_reason=self.loss_reason,
            lock_maintenance_valid=self.discontinuity_since_s is None)

    def recent_samples(self):
        return list(self.samples)[-self.required_count:]


def effective_visual_lock(status):
    """Identity is usable only while its maintenance evidence is valid."""
    return bool(status.confirmed and status.lock_maintenance_valid)


def stamp_to_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def closest_depth_frame(frames, detection_stamp_ns, max_delta_s):
    if detection_stamp_ns <= 0 or not frames:
        return None, math.inf
    best = min(frames, key=lambda item: abs(item.stamp_ns - detection_stamp_ns))
    delta_s = abs(best.stamp_ns - detection_stamp_ns) / 1e9
    if delta_s > max(0.0, float(max_delta_s)):
        return None, delta_s
    return best, delta_s


def median_distance(values):
    return float(np.median(np.asarray(values, dtype=np.float32)))


def estimate_bbox_depth(
        depth_image, encoding, detection, source_width, source_height,
        min_distance_m, max_distance_m, min_valid_ratio, roi_fraction=0.5,
        roi_mode='upper_eroded', bbox_inset_fraction=0.20,
        roi_vertical_start=0.25, roi_vertical_end=0.60):
    """BBox icinde dusuk-riskli ROI median; RGB bbox depth boyutuna olceklenir."""
    if depth_image is None or depth_image.ndim != 2:
        return DepthEstimate()
    depth_h, depth_w = depth_image.shape
    if min(depth_w, depth_h, source_width, source_height) <= 0:
        return DepthEstimate()

    scale_x = depth_w / float(source_width)
    scale_y = depth_h / float(source_height)
    x1 = float(detection.x1) * scale_x
    x2 = float(detection.x2) * scale_x
    y1 = float(detection.y1) * scale_y
    y2 = float(detection.y2) * scale_y
    if x2 <= x1 or y2 <= y1:
        return DepthEstimate()

    if str(roi_mode).lower() == 'center':
        fraction = min(1.0, max(0.1, float(roi_fraction)))
        cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        half_w = (x2 - x1) * fraction / 2.0
        half_h = (y2 - y1) * fraction / 2.0
        rx1, rx2 = cx - half_w, cx + half_w
        ry1, ry2 = cy - half_h, cy + half_h
    else:
        bbox_w, bbox_h = x2 - x1, y2 - y1
        inset = min(0.45, max(0.0, float(bbox_inset_fraction)))
        vertical_start = min(0.90, max(0.0, float(roi_vertical_start)))
        vertical_end = min(1.0, max(vertical_start + 0.05,
                                    float(roi_vertical_end)))
        rx1, rx2 = x1 + bbox_w * inset, x2 - bbox_w * inset
        ry1, ry2 = y1 + bbox_h * vertical_start, y1 + bbox_h * vertical_end

    ix1 = max(0, min(depth_w, int(math.floor(rx1))))
    ix2 = max(0, min(depth_w, int(math.ceil(rx2))))
    iy1 = max(0, min(depth_h, int(math.floor(ry1))))
    iy2 = max(0, min(depth_h, int(math.ceil(ry2))))
    if ix2 <= ix1 or iy2 <= iy1:
        return DepthEstimate()

    roi = np.asarray(depth_image[iy1:iy2, ix1:ix2])
    values = roi.astype(np.float32, copy=False).reshape(-1)
    normalized_encoding = str(encoding).lower()
    if normalized_encoding == '32fc1':
        values_m = values
    elif normalized_encoding in ('16uc1', 'mono16'):
        # Kurulu ZED wrapper openni_depth_mode: 16 bit unsigned, millimetre.
        values_m = values * 0.001
    else:
        return DepthEstimate()

    valid_mask = (
        np.isfinite(values_m) & (values_m > 0.0) &
        (values_m >= min_distance_m) & (values_m <= max_distance_m))
    valid_values = values_m[valid_mask]
    valid_ratio = (
        float(valid_values.size) / float(values_m.size)
        if values_m.size else 0.0)
    if valid_values.size == 0 or valid_ratio < min_valid_ratio:
        return DepthEstimate(
            valid=False, valid_ratio=valid_ratio,
            sample_count=int(valid_values.size))

    # Yeterli ornek varsa kenar/background aykiri degerlerini yuzdelikle ele.
    filtered = valid_values
    if valid_values.size >= 10:
        low, high = np.percentile(valid_values, (10.0, 90.0))
        percentile_mask = (valid_values >= low) & (valid_values <= high)
        if np.any(percentile_mask):
            filtered = valid_values[percentile_mask]
    distance = float(np.median(filtered))
    return DepthEstimate(
        valid=math.isfinite(distance), distance_m=distance,
        raw_distance_m=distance,
        valid_ratio=valid_ratio, sample_count=int(filtered.size))


def filter_yaw(previous, raw_yaw_deg, alpha):
    alpha = min(1.0, max(0.0, float(alpha)))
    if previous is None:
        return float(raw_yaw_deg)
    return alpha * float(raw_yaw_deg) + (1.0 - alpha) * float(previous)


def canonical_class(class_name):
    """Desteklenen buoy siniflarini red/green/black anahtarina indirger."""
    name = str(class_name).strip().lower()
    for color in ('red', 'green', 'black'):
        if name == color or name == f'{color} buoy':
            return color
    return name


def confirmation_count_for_color(
        color_name, standard_count=3, black_count=4):
    """Guidance confirmation esigini hedef rengine gore sec."""
    return max(3, int(
        black_count if canonical_class(color_name) == 'black'
        else standard_count))


def select_target_detection(detections, target_color_name, confidence):
    """Her mesaj icin stateless olarak en guvenli ayni-renk bbox'i sec."""
    if target_color_name not in ('red', 'green', 'black'):
        return None
    candidates = [
        detection for detection in detections
        if canonical_class(detection.class_name) == target_color_name and
        detection.confidence >= float(confidence) and
        detection.x2 > detection.x1 and detection.y2 > detection.y1
    ]
    return max(candidates, key=lambda item: item.confidence, default=None)


def select_conflicting_color_detection(
        detections, target_color_name, confidence):
    """Return fresh, confident buoy evidence contradicting Servo8 identity."""
    candidates = [
        detection for detection in detections
        if canonical_class(detection.class_name) in ('red', 'green', 'black')
        and canonical_class(detection.class_name) != target_color_name
        and detection.confidence >= float(confidence)
        and detection.x2 > detection.x1 and detection.y2 > detection.y1
    ]
    return max(candidates, key=lambda item: item.confidence, default=None)


def yaw_error_from_camera(target_center_x, camera_cx, camera_fx):
    return math.degrees(math.atan2(target_center_x - camera_cx, camera_fx))


def target_side_from_center(target_center_x, camera_cx, deadband_px):
    offset = float(target_center_x) - float(camera_cx)
    if offset < -max(0.0, float(deadband_px)):
        return 'left'
    if offset > max(0.0, float(deadband_px)):
        return 'right'
    return 'center'


def proposed_debug_command(
        distance_m, filtered_yaw_deg, stop_distance_m, slowdown_distance_m,
        max_linear_speed, max_yaw_rate, yaw_gain):
    """MAVROS'a bagli olmayan, yalniz analiz icin muhafazakar oneridir."""
    if distance_m <= stop_distance_m:
        return 0.0, 0.0, 'TARGET_REACHED_CANDIDATE'
    span = max(0.01, slowdown_distance_m - stop_distance_m)
    distance_scale = min(1.0, max(0.0, (distance_m - stop_distance_m) / span))
    yaw_scale = max(0.15, 1.0 - abs(filtered_yaw_deg) / 45.0)
    linear = min(max_linear_speed, max_linear_speed * distance_scale * yaw_scale)
    # Pozitif goruntu hatasi hedef sagda; REP-103 angular.z saga donuste negatif.
    yaw_rate = max(
        -max_yaw_rate,
        min(max_yaw_rate, -filtered_yaw_deg * yaw_gain))
    return float(linear), float(yaw_rate), 'TRACKING_DEBUG'


def gated_debug_command(
        inputs_valid, target_present, depth_valid, distance_m,
        filtered_yaw_deg, stop_distance_m, slowdown_distance_m,
        max_linear_speed, max_yaw_rate, yaw_gain):
    if not target_present:
        return 0.0, 0.0, 'TARGET_LOST'
    if not depth_valid:
        return 0.0, 0.0, 'DEPTH_INVALID'
    if not inputs_valid:
        return 0.0, 0.0, 'INHIBITED'
    return proposed_debug_command(
        distance_m, filtered_yaw_deg, stop_distance_m, slowdown_distance_m,
        max_linear_speed, max_yaw_rate, yaw_gain)


def confirmed_dry_run_command(
        inputs_valid, confirmation_state, target_present, depth_valid,
        depth_consistent_now, distance_m, filtered_yaw_deg,
        align_yaw_threshold_deg, contact_distance_m,
        final_approach_distance_m, slowdown_distance_m,
        max_linear_speed, final_linear_speed, max_yaw_rate, yaw_gain):
    """Diagnostic-only approach state machine; output is never sent to MAVROS."""
    if confirmation_state == 'TARGET_LOST':
        return 0.0, 0.0, 'TARGET_LOST'
    if confirmation_state == 'TARGET_TEMPORARILY_LOST' or not target_present:
        return 0.0, 0.0, 'TARGET_TEMPORARILY_LOST'
    if confirmation_state.startswith('TARGET_CANDIDATE_'):
        return 0.0, 0.0, confirmation_state
    if not depth_valid or not depth_consistent_now:
        return 0.0, 0.0, 'DEPTH_INCONSISTENT'
    if not inputs_valid:
        return 0.0, 0.0, 'INHIBITED'

    yaw_rate = max(
        -max_yaw_rate,
        min(max_yaw_rate, -float(filtered_yaw_deg) * float(yaw_gain)))
    if abs(filtered_yaw_deg) > max(0.0, float(align_yaw_threshold_deg)):
        return 0.0, float(yaw_rate), 'ALIGN'
    if distance_m <= contact_distance_m:
        return 0.0, 0.0, 'CONTACT_CANDIDATE'
    if distance_m <= final_approach_distance_m:
        span = max(0.05, final_approach_distance_m - contact_distance_m)
        scale = min(1.0, max(0.0, (distance_m - contact_distance_m) / span))
        linear = max(0.0, float(final_linear_speed)) * max(0.20, scale)
        return float(linear), float(yaw_rate), 'FINAL_APPROACH'
    span = max(0.05, slowdown_distance_m - final_approach_distance_m)
    scale = min(1.0, max(0.0, (distance_m - final_approach_distance_m) / span))
    linear = max_linear_speed * max(0.25, scale)
    return float(linear), float(yaw_rate), 'APPROACH'


def evaluate_real_motion_readiness(
        mavros_connected, armed, actual_mode_guided, gps_fresh,
        ekf_healthy, heading_fresh, servo8_valid, target_confirmed,
        depth_fresh_consistent, operator_override, emergency,
        debug_only, command_allowed, enable_motion,
        enable_setpoint_publish):
    """Pure readiness audit. It cannot publish or call a ROS service."""
    checks = (
        ('mavros_disconnected', mavros_connected),
        ('not_armed', armed),
        ('not_guided', actual_mode_guided),
        ('gps_not_fresh', gps_fresh),
        ('ekf_not_healthy', ekf_healthy),
        ('heading_not_fresh', heading_fresh),
        ('servo8_invalid', servo8_valid),
        ('target_unconfirmed', target_confirmed),
        ('depth_not_fresh_or_consistent', depth_fresh_consistent),
        ('operator_override', not operator_override),
        ('emergency', not emergency),
        ('debug_only', not debug_only),
        ('command_not_allowed', command_allowed),
        ('motion_disabled', enable_motion),
        ('setpoint_publish_disabled', enable_setpoint_publish),
    )
    reasons = [reason for reason, passed in checks if not passed]
    return not reasons, reasons


def evaluate_diagnostic_simulation_gate(
        requested, debug_only, command_allowed, enable_motion,
        enable_setpoint_publish, send_velocity, armed,
        operator_override, emergency):
    """Authorize only a fully inhibited, disarmed diagnostic simulation."""
    if not requested:
        return False, 'disabled'
    if not debug_only:
        return False, 'rejected_not_debug'
    if armed:
        return False, 'rejected_armed'
    if (command_allowed or enable_motion or
            enable_setpoint_publish or send_velocity):
        return False, 'rejected_motion_gate_open'
    if operator_override:
        return False, 'rejected_override'
    if emergency:
        return False, 'rejected_emergency'
    return True, 'enabled_safe_dry_run'


@dataclass
class SimulatedP3Output:
    state: str
    previous_state: str
    transition_reason: str
    proposed_linear: float = 0.0
    proposed_yaw: float = 0.0
    would_request_guided: bool = False
    would_publish_motion: bool = False
    would_request_hold: bool = False
    search_step_index: int = -1
    search_heading_offset_deg: float = 0.0
    search_settle_remaining_s: float = 0.0
    target_seen_during_step: bool = False
    abort_reason: str = ''


class SimulatedP3StateMachine:
    """Dry-run-only P3 orchestration with no command or mode interfaces."""

    SEARCH_PATTERN_FACTORS = (0, 1, 0, -1, 2, 0, -2, 3, 0, -3)

    def __init__(self, search_step_deg=5.0, search_limit_deg=15.0,
                 search_settle_s=1.3, contact_confirm_duration_s=0.8,
                 max_yaw_rate=0.4, yaw_gain=0.02):
        self.search_step_deg = max(0.1, float(search_step_deg))
        self.search_limit_deg = max(
            self.search_step_deg, float(search_limit_deg))
        self.search_settle_s = max(0.1, float(search_settle_s))
        self.contact_confirm_duration_s = max(
            0.1, float(contact_confirm_duration_s))
        self.max_yaw_rate = max(0.0, float(max_yaw_rate))
        self.yaw_gain = max(0.0, float(yaw_gain))
        self.state = 'P3_WAITING'
        self.search_step_index = -1
        self.search_started_at = None
        self.contact_started_at = None

    def reset_for_p3_exit(self, reason='p3_inactive'):
        """Clear every dry-run latch/transient and return a stopped output."""
        previous = self.state
        self.state = 'P3_WAITING'
        self.search_step_index = -1
        self.search_started_at = None
        self.contact_started_at = None
        return SimulatedP3Output(
            state=self.state,
            previous_state=previous,
            transition_reason=reason,
            proposed_linear=0.0,
            proposed_yaw=0.0,
            would_request_guided=False,
            would_publish_motion=False,
            would_request_hold=False,
            abort_reason='')

    def _transition(self, new_state, reason, now_s):
        previous = self.state
        if new_state != self.state:
            self.state = new_state
            if new_state == 'P3_SEARCH_SIM':
                self.search_step_index = 0
                self.search_started_at = now_s
            if new_state != 'P3_CONTACT_CANDIDATE':
                self.contact_started_at = None
        return previous, reason

    def _search_values(self, now_s, target_seen):
        if self.search_step_index < 0:
            self.search_step_index = 0
            self.search_started_at = now_s
        elapsed = max(0.0, now_s - self.search_started_at)
        if not target_seen and elapsed >= self.search_settle_s:
            self.search_step_index = (
                self.search_step_index + 1) % len(self.SEARCH_PATTERN_FACTORS)
            self.search_started_at = now_s
            elapsed = 0.0
        factor = self.SEARCH_PATTERN_FACTORS[self.search_step_index]
        offset = max(
            -self.search_limit_deg,
            min(self.search_limit_deg, factor * self.search_step_deg))
        remaining = max(0.0, self.search_settle_s - elapsed)
        yaw = max(
            -self.max_yaw_rate,
            min(self.max_yaw_rate, offset * self.yaw_gain))
        return offset, remaining, yaw

    def update(
            self, now_s, p3_active, precheck_ok, precheck_reason,
            confirmation_state, target_present, target_confirmed,
            depth_fresh_consistent, yaw_error_deg, distance_m,
            align_threshold_deg, final_distance_m, contact_distance_m,
            base_linear, base_yaw, emergency=False,
            operator_override=False, mavros_connected=True):
        now_s = float(now_s)
        previous = self.state
        reason = 'state_unchanged'
        abort_reason = ''

        if not p3_active:
            return self.reset_for_p3_exit('mission_state_not_parkur3')
        if emergency or operator_override:
            abort_reason = 'emergency' if emergency else 'operator_override'
            previous, reason = self._transition(
                'P3_ABORTED', abort_reason, now_s)
        elif self.state == 'P3_ABORTED':
            abort_reason = 'abort_latched_until_p3_exit'
            reason = abort_reason
        elif not mavros_connected and self.state not in (
                'P3_WAITING', 'P3_PRECHECK'):
            abort_reason = 'mavros_disconnected'
            previous, reason = self._transition(
                'P3_ABORTED', abort_reason, now_s)
        elif not precheck_ok:
            if self.state in ('P3_WAITING', 'P3_PRECHECK'):
                previous, reason = self._transition(
                    'P3_PRECHECK',
                    precheck_reason or 'precheck_incomplete', now_s)
            else:
                abort_reason = precheck_reason or 'critical_sensor_stale'
                previous, reason = self._transition(
                    'P3_ABORTED', abort_reason, now_s)
        elif self.state in ('P3_WAITING', 'P3_PRECHECK'):
            previous, reason = self._transition(
                'P3_GUIDED_READY_SIM', 'dry_run_precheck_passed', now_s)
        elif self.state == 'P3_COMPLETE_SIM':
            reason = 'complete_latched'
        elif confirmation_state == 'TARGET_TEMPORARILY_LOST':
            previous, reason = self._transition(
                'P3_TEMPORARILY_LOST', 'target_temporarily_lost', now_s)
        elif confirmation_state == 'TARGET_LOST' or not target_present:
            previous, reason = self._transition(
                'P3_SEARCH_SIM', 'target_not_confirmed_or_reacquire_timeout',
                now_s)
        elif not target_confirmed:
            previous, reason = self._transition(
                'P3_TARGET_CONFIRMING', confirmation_state, now_s)
        elif not depth_fresh_consistent:
            previous, reason = self._transition(
                'P3_TARGET_CONFIRMING', 'depth_not_fresh_or_consistent', now_s)
        elif abs(yaw_error_deg) > align_threshold_deg:
            previous, reason = self._transition(
                'P3_ALIGN_SIM', 'yaw_alignment_required', now_s)
        elif distance_m <= contact_distance_m:
            if self.state != 'P3_CONTACT_CANDIDATE':
                self.contact_started_at = now_s
            elapsed = max(0.0, now_s - (self.contact_started_at or now_s))
            if elapsed >= self.contact_confirm_duration_s:
                previous, reason = self._transition(
                    'P3_COMPLETE_SIM', 'contact_duration_confirmed_dry_run',
                    now_s)
            else:
                previous, reason = self._transition(
                    'P3_CONTACT_CANDIDATE', 'contact_distance_candidate', now_s)
        elif distance_m <= final_distance_m:
            previous, reason = self._transition(
                'P3_FINAL_APPROACH_SIM', 'inside_final_approach_distance',
                now_s)
        else:
            previous, reason = self._transition(
                'P3_APPROACH_SIM', 'confirmed_aligned_target', now_s)

        linear = 0.0
        yaw = 0.0
        search_offset = 0.0
        settle_remaining = 0.0
        target_seen_step = False
        would_publish = False
        if self.state == 'P3_SEARCH_SIM':
            search_offset, settle_remaining, yaw = self._search_values(
                now_s, target_present)
            target_seen_step = bool(target_present)
        elif self.state == 'P3_ALIGN_SIM':
            yaw = float(base_yaw)
            would_publish = abs(yaw) > 0.0
        elif self.state in ('P3_APPROACH_SIM', 'P3_FINAL_APPROACH_SIM'):
            linear = float(base_linear)
            yaw = float(base_yaw)
            would_publish = abs(linear) > 0.0 or abs(yaw) > 0.0

        guided_states = {
            'P3_GUIDED_READY_SIM', 'P3_SEARCH_SIM',
            'P3_TARGET_CONFIRMING', 'P3_ALIGN_SIM', 'P3_APPROACH_SIM',
            'P3_FINAL_APPROACH_SIM', 'P3_CONTACT_CANDIDATE',
        }
        return SimulatedP3Output(
            state=self.state, previous_state=previous,
            transition_reason=reason, proposed_linear=linear,
            proposed_yaw=yaw,
            would_request_guided=self.state in guided_states,
            would_publish_motion=would_publish,
            would_request_hold=self.state == 'P3_COMPLETE_SIM',
            search_step_index=(
                self.search_step_index if self.state == 'P3_SEARCH_SIM' else -1),
            search_heading_offset_deg=search_offset,
            search_settle_remaining_s=settle_remaining,
            target_seen_during_step=target_seen_step,
            abort_reason=abort_reason)


class Parkur3GuidanceNode(Node):

    def __init__(self):
        super().__init__('parkur3_guidance_node')

        defaults = {
            'enabled': True,
            'debug_only': True,
            'simulate_p3_active': False,
            'servo8_color_topic': '/servo8/target_color',
            'servo8_status_topic': '/servo8/status',
            'hsv_detections_topic': '/hsv/detections',
            'camera_info_topic': '/zed/zed_node/rgb/color/rect/camera_info',
            'depth_topic': '/zed/zed_node/depth/depth_registered',
            'mavros_state_topic': '/mavros/state',
            'mission_state_topic': '/mission/state',
            'fcu_feedback_topic': '/parkur3/fcu_feedback',
            'yaw_error_topic': '/parkur3/yaw_error_deg',
            'guidance_status_topic': '/parkur3/guidance_status',
            'selected_detection_topic': '/parkur3/selected_detection',
            'detection_stamp_topic': '/hsv/detection_stamp',
            'detection_timeout_s': 3.0,
            'servo8_timeout_s': 5.0,
            'camera_info_timeout_s': 2.0,
            'depth_timeout_s': 3.0,
            'min_depth_valid_ratio': 0.25,
            'min_target_distance_m': 0.30,
            'max_target_distance_m': 20.0,
            'slowdown_distance_m': 4.0,
            'stop_distance_m': 1.5,
            'yaw_filter_alpha': 0.35,
            'proposed_max_linear_speed': 0.50,
            'proposed_max_yaw_rate': 0.40,
            'proposed_yaw_gain': 0.02,
            'fallback_image_width': 1280,
            'fallback_horizontal_fov_deg': 90.0,
            'center_deadband_px': 40.0,
            'target_confidence': 0.20,
            'target_confirm_count': 3,
            'target_black_confirm_count': 4,
            'target_confirm_window_s': 2.0,
            'target_confirm_max_gap_s': 0.80,
            'target_reacquire_grace_s': 1.0,
            'target_match_min_iou': 0.10,
            'target_match_max_center_delta': 0.35,
            'target_match_max_size_ratio': 2.50,
            'depth_consistency_max_spread_m': 0.60,
            'depth_consistency_max_spread_ratio': 0.20,
            'min_depth_sample_count': 10,
            'align_yaw_threshold_deg': 8.0,
            'final_approach_distance_m': 2.0,
            'contact_distance_m': 1.0,
            'proposed_final_linear_speed': 0.15,
            'search_step_deg': 5.0,
            'search_limit_deg': 15.0,
            'search_settle_s': 1.3,
            'contact_confirm_duration_s': 0.8,
            'max_detection_source_age_s': 0.75,
            'hsv_heartbeat_timeout_s': 1.50,
            'hsv_stale_abort_grace_s': 1.50,
            'max_depth_source_age_s': 0.75,
            'max_detection_depth_delta_s': 0.15,
            'depth_roi_mode': 'upper_eroded',
            'depth_roi_fraction': 0.50,
            'depth_bbox_inset_fraction': 0.20,
            'depth_roi_vertical_start': 0.25,
            'depth_roi_vertical_end': 0.60,
            'status_rate_hz': 10.0,
            'target_lost_grace_s': 0.35,
            'align_enter_deg': 5.0,
            'align_exit_deg': 8.0,
            'align_hold_s': 0.30,
            'search_yaw_rate_deg_s': 12.0,
            'search_stage1_deg': 5.0,
            'search_stage2_deg': 10.0,
            'search_stage3_deg': 10.0,
            'search_timeout_s': 25.0,
            'reacquire_window_deg': 10.0,
            'reacquire_timeout_s': 4.0,
            'attack_speed_mps': 0.20,
            'attack_speed_medium_mps': 0.15,
            'attack_speed_large_error_mps': 0.08,
            'attack_yaw_soft_deg': 5.0,
            'attack_yaw_hard_deg': 15.0,
            'terminal_speed_mps': 0.11,
            'terminal_depth_m': 1.20,
            'terminal_bbox_ratio': 0.25,
            'terminal_commit_min_s': 1.50,
            'terminal_commit_max_s': 4.00,
            'impact_depth_m': 0.45,
            'impact_bbox_ratio': 0.55,
            'impact_confirm_s': 0.50,
            'allow_visual_only_impact': False,
            'search_initial_half_angle_deg': 5.0,
            'search_second_half_angle_deg': 10.0,
            'search_max_half_angle_deg': 10.0,
            # Deprecated compatibility parameters: yaw-only search never
            # consumes them and always reports zero advance telemetry.
            'search_advance_distance_m': 0.0,
            'search_advance_speed_mps': 0.0,
            'search_advance_timeout_s': 20.0,
            'search_gps_completion_confirm_samples': 3,
            'search_widen_after_advances': 3,
            'search_max_advances': 5,
            'search_heading_tolerance_deg': 1.5,
            'search_heading_kp': 0.8,
            'search_yaw_rate_rps': 0.10,
            'attack_yaw_kp': 0.60,
            'attack_error_fast_norm': 0.08,
            'attack_error_medium_norm': 0.20,
            'attack_error_slow_norm': 0.35,
            'attack_speed_fast_mps': 0.20,
            'attack_speed_slow_mps': 0.08,
            'depth_slow_distance_m': 2.0,
            'depth_near_speed_mps': 0.11,
            'depth_invalid_grace_s': 0.35,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.enabled = bool(self._param('enabled'))
        self.debug_only = bool(self._param('debug_only'))
        self.detection_timeout = max(0.01, float(self._param('detection_timeout_s')))
        self.servo8_timeout = max(0.01, float(self._param('servo8_timeout_s')))
        self.camera_info_timeout = max(
            0.01, float(self._param('camera_info_timeout_s')))
        self.depth_timeout = max(0.01, float(self._param('depth_timeout_s')))
        self.min_depth_valid_ratio = min(
            1.0, max(0.0, float(self._param('min_depth_valid_ratio'))))
        self.min_target_distance = float(self._param('min_target_distance_m'))
        self.max_target_distance = float(self._param('max_target_distance_m'))
        self.slowdown_distance = float(self._param('slowdown_distance_m'))
        self.stop_distance = float(self._param('stop_distance_m'))
        self.yaw_filter_alpha = float(self._param('yaw_filter_alpha'))
        self.proposed_max_linear = float(
            self._param('proposed_max_linear_speed'))
        self.proposed_max_yaw = float(self._param('proposed_max_yaw_rate'))
        self.proposed_yaw_gain = float(self._param('proposed_yaw_gain'))
        self.fallback_width = int(self._param('fallback_image_width'))
        self.fallback_hfov_deg = float(
            self._param('fallback_horizontal_fov_deg'))
        self.center_deadband_px = max(
            0.0, float(self._param('center_deadband_px')))
        self.target_confidence = float(self._param('target_confidence'))
        self.min_depth_sample_count = max(
            1, int(self._param('min_depth_sample_count')))
        self.align_yaw_threshold = max(
            0.0, float(self._param('align_yaw_threshold_deg')))
        self.final_approach_distance = float(
            self._param('final_approach_distance_m'))
        self.contact_distance = float(self._param('contact_distance_m'))
        self.proposed_final_linear = max(
            0.0, float(self._param('proposed_final_linear_speed')))
        self.search_step_deg = float(self._param('search_step_deg'))
        self.search_limit_deg = float(self._param('search_limit_deg'))
        self.search_settle_s = float(self._param('search_settle_s'))
        self.contact_confirm_duration = float(
            self._param('contact_confirm_duration_s'))
        self.max_detection_source_age = max(
            0.01, float(self._param('max_detection_source_age_s')))
        self.hsv_heartbeat_timeout = max(
            0.01, float(self._param('hsv_heartbeat_timeout_s')))
        self.hsv_stale_grace = FreshnessGrace(
            self._param('hsv_stale_abort_grace_s'))
        self.max_depth_source_age = max(
            0.01, float(self._param('max_depth_source_age_s')))
        self.max_detection_depth_delta = max(
            0.0, float(self._param('max_detection_depth_delta_s')))
        self.depth_roi_mode = str(self._param('depth_roi_mode'))
        self.depth_roi_fraction = float(self._param('depth_roi_fraction'))
        self.depth_bbox_inset_fraction = float(
            self._param('depth_bbox_inset_fraction'))
        self.depth_roi_vertical_start = float(
            self._param('depth_roi_vertical_start'))
        self.depth_roi_vertical_end = float(
            self._param('depth_roi_vertical_end'))

        self.target_color = TargetColor.UNKNOWN
        self.target_color_name = 'unknown'
        self.servo8_status = None
        self.servo8_status_time = None
        self.detections = []
        self.detection_time = None
        self.hsv_heartbeat_time = None
        self.hsv_heartbeat_source_stamp_ns = 0
        self.detection_source_stamp_ns = 0
        self.detection_source_frame_id = ''
        self.last_consumed_detection_stamp_ns = 0
        self.detection_stamp_matcher = DetectionStampMatcher()
        self.camera_fx = 0.0
        self.camera_cx = 0.0
        self.camera_info_time = None
        self.camera_width = self.fallback_width
        self.camera_height = 720
        self.depth_image = None
        self.depth_message = None
        self.depth_time = None
        self.depth_frame_id = ''
        self.depth_width = 0
        self.depth_height = 0
        self.depth_encoding = ''
        self.depth_frames = deque(maxlen=10)
        self.matched_depth_frame = None
        self.detection_depth_delta_s = math.inf
        self.cached_depth_estimate = DepthEstimate()
        self.cached_pair_key = None
        self.distance_history = deque(maxlen=3)
        self.mavros_connected = False
        self.armed = False
        self.flight_mode = ''
        self.fcu_feedback = None
        self.mission_state = MissionState.STATE_BOOT
        self.operator_override = False
        self.emergency = False
        self.filtered_yaw_error_deg = None
        self.detection_generation = 0
        self.confirmation_processed_generation = 0
        self.confirmation = TargetConfirmationTracker(
            required_count=int(self._param('target_confirm_count')),
            window_s=float(self._param('target_confirm_window_s')),
            max_gap_s=float(self._param('target_confirm_max_gap_s')),
            reacquire_grace_s=float(self._param('target_reacquire_grace_s')),
            min_iou=float(self._param('target_match_min_iou')),
            max_center_delta=float(
                self._param('target_match_max_center_delta')),
            max_size_ratio=float(self._param('target_match_max_size_ratio')),
            max_depth_spread_m=float(
                self._param('depth_consistency_max_spread_m')),
            max_depth_spread_ratio=float(
                self._param('depth_consistency_max_spread_ratio')))
        p3_config = dict(
            target_lost_grace_s=float(self._param('target_lost_grace_s')),
            align_enter_deg=float(self._param('align_enter_deg')),
            align_exit_deg=float(self._param('align_exit_deg')),
            align_hold_s=float(self._param('align_hold_s')),
            search_yaw_rate_deg_s=float(self._param('search_yaw_rate_deg_s')),
            search_stages_deg=(float(self._param('search_stage1_deg')),
                               float(self._param('search_stage2_deg')),
                               float(self._param('search_stage3_deg'))),
            search_timeout_s=float(self._param('search_timeout_s')),
            reacquire_window_deg=float(self._param('reacquire_window_deg')),
            reacquire_timeout_s=float(self._param('reacquire_timeout_s')),
            attack_speed_mps=float(self._param('attack_speed_mps')),
            attack_speed_medium_mps=float(self._param('attack_speed_medium_mps')),
            attack_speed_large_error_mps=float(
                self._param('attack_speed_large_error_mps')),
            attack_yaw_soft_deg=float(self._param('attack_yaw_soft_deg')),
            attack_yaw_hard_deg=float(self._param('attack_yaw_hard_deg')),
            terminal_speed_mps=float(self._param('terminal_speed_mps')),
            terminal_depth_m=float(self._param('terminal_depth_m')),
            terminal_bbox_ratio=float(self._param('terminal_bbox_ratio')),
            terminal_commit_min_s=float(
                self._param('terminal_commit_min_s')),
            terminal_commit_max_s=float(self._param('terminal_commit_max_s')),
            impact_depth_m=float(self._param('impact_depth_m')),
            impact_bbox_ratio=float(self._param('impact_bbox_ratio')),
            impact_confirm_s=float(self._param('impact_confirm_s')),
            allow_visual_only_impact=bool(
                self._param('allow_visual_only_impact')),
            yaw_gain=float(self._param('proposed_yaw_gain')),
            max_yaw_rate_deg_s=math.degrees(self.proposed_max_yaw))
        p3_config.update(
            search_initial_half_angle_deg=float(self._param(
                'search_initial_half_angle_deg')),
            search_second_half_angle_deg=float(self._param(
                'search_second_half_angle_deg')),
            search_max_half_angle_deg=float(self._param(
                'search_max_half_angle_deg')),
            search_advance_distance_m=float(self._param(
                'search_advance_distance_m')),
            search_advance_speed_mps=float(self._param(
                'search_advance_speed_mps')),
            search_advance_timeout_s=float(self._param(
                'search_advance_timeout_s')),
            search_widen_after_advances=int(self._param(
                'search_widen_after_advances')),
            search_max_advances=int(self._param('search_max_advances')),
            search_heading_tolerance_deg=float(self._param(
                'search_heading_tolerance_deg')),
            search_heading_kp=float(self._param('search_heading_kp')),
            search_yaw_rate_rps=float(self._param('search_yaw_rate_rps')),
            search_settle_s=float(self._param('search_settle_s')),
            attack_yaw_kp=float(self._param('attack_yaw_kp')),
            max_yaw_rate_rps=float(self.proposed_max_yaw),
            attack_error_fast_norm=float(self._param(
                'attack_error_fast_norm')),
            attack_error_medium_norm=float(self._param(
                'attack_error_medium_norm')),
            attack_error_slow_norm=float(self._param(
                'attack_error_slow_norm')),
            attack_speed_fast_mps=float(self._param(
                'attack_speed_fast_mps')),
            attack_speed_slow_mps=float(self._param(
                'attack_speed_slow_mps')),
            depth_slow_distance_m=float(self._param(
                'depth_slow_distance_m')),
            depth_near_speed_mps=float(self._param(
                'depth_near_speed_mps')),
            depth_invalid_grace_s=float(self._param(
                'depth_invalid_grace_s')))
        self.production_p3 = Parkur3StateMachine(**p3_config)
        self.diagnostic_p3 = Parkur3StateMachine(**p3_config)
        self.diagnostic_p3_lifecycle = DiagnosticP3Lifecycle(
            self.diagnostic_p3)
        self.cv_bridge = CvBridge()

        self.yaw_pub = self.create_publisher(
            Float32, str(self._param('yaw_error_topic')), COMMAND_QOS)
        self.status_pub = self.create_publisher(
            Parkur3GuidanceStatus,
            str(self._param('guidance_status_topic')), STATE_QOS)
        self.selected_pub = self.create_publisher(
            Parkur3SelectedDetection,
            str(self._param('selected_detection_topic')), STATE_QOS)
        self.proposed_linear_pub = self.create_publisher(
            Float32, '/parkur3/proposed_linear_speed', COMMAND_QOS)
        self.proposed_yaw_pub = self.create_publisher(
            Float32, '/parkur3/proposed_yaw_rate', COMMAND_QOS)
        self.controller_state_pub = self.create_publisher(
            String, '/parkur3/controller_state', COMMAND_QOS)

        self.create_subscription(
            TargetColor, str(self._param('servo8_color_topic')),
            self.on_target_color, STATE_QOS)
        self.create_subscription(
            Servo8ColorStatus, str(self._param('servo8_status_topic')),
            self.on_servo8_status, STATE_QOS)
        self.create_subscription(
            String, str(self._param('hsv_detections_topic')),
            self.on_detections, COMMAND_QOS)
        self.create_subscription(
            Header, str(self._param('detection_stamp_topic')),
            self.on_detection_stamp, COMMAND_QOS)
        self.camera_info_sub = None
        self.depth_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.depth_sub = None
        self.create_subscription(
            MavrosState, str(self._param('mavros_state_topic')),
            self.on_mavros_state, SENSOR_QOS)
        self.create_subscription(
            MissionState, str(self._param('mission_state_topic')),
            self.on_mission_state, STATE_QOS)
        self.create_subscription(
            Parkur3FcuFeedback, str(self._param('fcu_feedback_topic')),
            self.on_fcu_feedback, COMMAND_QOS)

        if self._compute_active():
            self._set_sensor_subscriptions(True)

        status_rate = max(1.0, float(self._param('status_rate_hz')))
        self.create_timer(1.0 / status_rate, self.publish_debug)

        if not self.debug_only:
            self.get_logger().warn(
                'debug_only=false istendi ancak bu node komut uretmez; '
                'command_allowed daima false kalacak.')
        self.get_logger().info(
            'Parkur 3 guidance DEBUG basladi: hareket/mode/PWM komutu YOK')

    def _param(self, name):
        return self.get_parameter(name).value

    def _compute_active(self):
        return p3_guidance_compute_required(
            self.mission_state, bool(self._param('simulate_p3_active')))

    def _set_sensor_subscriptions(self, active):
        """Idempotently own registered depth/camera info only during P3."""
        if active:
            if self.camera_info_sub is None:
                self.camera_info_sub = self.create_subscription(
                    CameraInfo, str(self._param('camera_info_topic')),
                    self.on_camera_info, SENSOR_QOS)
            if self.depth_sub is None:
                self.depth_sub = self.create_subscription(
                    Image, str(self._param('depth_topic')),
                    self.on_depth, self.depth_qos)
            return
        if self.camera_info_sub is not None:
            self.destroy_subscription(self.camera_info_sub)
            self.camera_info_sub = None
        if self.depth_sub is not None:
            self.destroy_subscription(self.depth_sub)
            self.depth_sub = None
        self.depth_image = None
        self.depth_message = None
        self.depth_time = None
        self.depth_frames.clear()
        self._reset_depth_tracking()

    def _age(self, stamp):
        if stamp is None:
            return math.inf
        return max(0.0, (self.get_clock().now() - stamp).nanoseconds / 1e9)

    def _age_ms(self, stamp):
        age = self._age(stamp)
        return float(age * 1000.0) if math.isfinite(age) else -1.0

    def _source_age(self, stamp_ns):
        if stamp_ns <= 0:
            return math.inf
        now_ns = self.get_clock().now().nanoseconds
        return max(0.0, (now_ns - stamp_ns) / 1e9)

    def _reset_depth_tracking(self):
        self.distance_history.clear()
        self.cached_pair_key = None
        self.cached_depth_estimate = DepthEstimate()
        self.matched_depth_frame = None
        self.detection_depth_delta_s = math.inf
        self.confirmation.clear('target_color_changed')

    def on_target_color(self, msg):
        new_color = int(msg.color)
        if (self.mission_state not in (
                MissionState.STATE_BOOT, MissionState.STATE_READY) and
                self.target_color != TargetColor.UNKNOWN and
                new_color != self.target_color):
            self.get_logger().warn(
                'Mission target color is locked; mid-mission change rejected')
            return
        if new_color != self.target_color:
            self._reset_depth_tracking()
        self.target_color = new_color
        self.target_color_name = COLOR_NAMES.get(self.target_color, 'unknown')
        self.confirmation.set_required_count(
            confirmation_count_for_color(
                self.target_color_name,
                self._param('target_confirm_count'),
                self._param('target_black_confirm_count')),
            reason='target_color_confirmation_count_changed')

    def on_servo8_status(self, msg):
        self.servo8_status = msg
        self.servo8_status_time = self.get_clock().now()

    def on_detection_stamp(self, msg):
        stamp_ns = stamp_to_ns(msg.stamp)
        now = self.get_clock().now()
        now_s = now.nanoseconds / 1e9
        # This Header is emitted for every processed frame, including
        # no_detection. Detector liveness must not wait for String pairing.
        self.hsv_heartbeat_time = now
        self.hsv_heartbeat_source_stamp_ns = stamp_ns
        pair = self.detection_stamp_matcher.add_stamp(stamp_ns, msg, now_s)
        if pair is not None:
            self._process_detection_pair(pair)

    def on_detections(self, msg):
        now_s = self.get_clock().now().nanoseconds / 1e9
        pair = self.detection_stamp_matcher.add_detection(msg.data, now_s)
        if pair is not None:
            self._process_detection_pair(pair)

    def _process_detection_pair(self, pair):
        self.detection_generation += 1
        self.detection_time = self.get_clock().now()
        self.detection_source_stamp_ns = pair.stamp_ns
        self.detection_source_frame_id = str(pair.header.frame_id)
        self.last_consumed_detection_stamp_ns = pair.stamp_ns
        if pair.payload.strip().lower() == 'no_detection':
            self.detections = []
            self.distance_history.clear()
            self.cached_depth_estimate = DepthEstimate()
            self.cached_pair_key = None
            self.matched_depth_frame = None
            self.detection_depth_delta_s = math.inf
            return
        parsed = []
        for match in DETECTION_RE.finditer(pair.payload):
            parsed.append(Detection(
                class_name=match.group('class_name').strip().lower(),
                confidence=float(match.group('confidence')),
                x1=float(match.group('x1')),
                y1=float(match.group('y1')),
                x2=float(match.group('x2')),
                y2=float(match.group('y2')),
            ))
        self.detections = parsed

    def on_camera_info(self, msg):
        fx = float(msg.k[0])
        cx = float(msg.k[2])
        if math.isfinite(fx) and fx > 0.0 and math.isfinite(cx):
            self.camera_fx = fx
            self.camera_cx = cx
            self.camera_width = int(msg.width) or self.fallback_width
            self.camera_height = int(msg.height) or self.camera_height
            self.camera_info_time = self.get_clock().now()

    def on_depth(self, msg):
        if not self._compute_active():
            return
        encoding = str(msg.encoding)
        if encoding.lower() not in ('32fc1', '16uc1', 'mono16'):
            self.get_logger().warn(
                f'Desteklenmeyen ZED depth encoding: {encoding}',
                throttle_duration_sec=5.0)
            return
        try:
            image = self.cv_bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
        except Exception as exc:
            self.get_logger().warn(
                f'Depth cv_bridge hatasi: {exc}',
                throttle_duration_sec=5.0)
            return
        array = np.asarray(image)
        if array.ndim != 2 or array.shape != (int(msg.height), int(msg.width)):
            self.get_logger().warn(
                'Depth goruntu boyutu/shape uyusmuyor',
                throttle_duration_sec=5.0)
            return
        # Tam depth kopyasi yapma: ROS mesajini referansla tutarak CvBridge
        # gorunumunun buffer omrunu koru. Yeni kare gelince ikisi de degisir.
        self.depth_message = msg
        self.depth_image = array
        self.depth_time = self.get_clock().now()
        self.depth_frame_id = str(msg.header.frame_id)
        self.depth_width = int(msg.width)
        self.depth_height = int(msg.height)
        self.depth_encoding = encoding
        frame = DepthFrame(
            stamp_ns=stamp_to_ns(msg.header.stamp),
            image=array,
            message=msg,
            encoding=encoding,
            frame_id=str(msg.header.frame_id),
            width=int(msg.width),
            height=int(msg.height),
        )
        if frame.stamp_ns > 0:
            self.depth_frames.append(frame)

    def on_mavros_state(self, msg):
        self.mavros_connected = bool(msg.connected)
        self.armed = bool(msg.armed)
        self.flight_mode = str(msg.mode)

    def on_mission_state(self, msg):
        self.mission_state = int(msg.state)
        self.operator_override = bool(msg.operator_override)
        self.emergency = (msg.state == MissionState.STATE_EMERGENCY)
        self._set_sensor_subscriptions(self._compute_active())

    def on_fcu_feedback(self, msg):
        self.fcu_feedback = msg

    def _select_target(self, detection_fresh):
        if not detection_fresh or self.target_color_name == 'unknown':
            return None
        return select_target_detection(
            self.detections, self.target_color_name, self.target_confidence)

    def _depth_for_target(self, target, detection_source_fresh):
        if target is None or not detection_source_fresh:
            return DepthEstimate()
        frame, delta_s = closest_depth_frame(
            self.depth_frames,
            self.detection_source_stamp_ns,
            self.max_detection_depth_delta)
        self.detection_depth_delta_s = delta_s
        self.matched_depth_frame = frame
        if frame is None or self._source_age(frame.stamp_ns) > self.max_depth_source_age:
            return DepthEstimate()

        pair_key = (self.detection_source_stamp_ns, frame.stamp_ns)
        if pair_key == self.cached_pair_key:
            return self.cached_depth_estimate

        estimate = estimate_bbox_depth(
            frame.image, frame.encoding, target,
            self.camera_width, self.camera_height,
            self.min_target_distance, self.max_target_distance,
            self.min_depth_valid_ratio,
            roi_fraction=self.depth_roi_fraction,
            roi_mode=self.depth_roi_mode,
            bbox_inset_fraction=self.depth_bbox_inset_fraction,
            roi_vertical_start=self.depth_roi_vertical_start,
            roi_vertical_end=self.depth_roi_vertical_end)
        if estimate.valid:
            self.distance_history.append(estimate.distance_m)
            estimate.distance_m = median_distance(self.distance_history)
        self.cached_pair_key = pair_key
        self.cached_depth_estimate = estimate
        return estimate

    def _camera_model(self):
        if (self.camera_info_time is not None and
                self._age(self.camera_info_time) <= self.camera_info_timeout and
                self.camera_fx > 0.0):
            return True, 'camera_info', self.camera_fx, self.camera_cx

        hfov_rad = math.radians(self.fallback_hfov_deg)
        valid = (
            self.fallback_width > 0 and math.isfinite(hfov_rad) and
            0.0 < hfov_rad < math.pi)
        if not valid:
            return False, 'invalid', 0.0, 0.0
        fx = self.fallback_width / (2.0 * math.tan(hfov_rad / 2.0))
        return math.isfinite(fx) and fx > 0.0, 'fallback', fx, self.fallback_width / 2.0

    def publish_debug(self):
        # Preserve lightweight state/safety subscriptions, but avoid all
        # target/depth/search computation outside the P3 lifecycle.
        if not self._compute_active():
            return
        now_s = self.get_clock().now().nanoseconds / 1e9
        detection_source_age = self._source_age(
            self.detection_source_stamp_ns)
        detection_fresh = (
            self.detection_source_stamp_ns > 0 and
            detection_source_age <= self.max_detection_source_age and
            self.detection_time is not None and
            self._age(self.detection_time) <= self.detection_timeout)
        hsv_heartbeat_age = self._age(self.hsv_heartbeat_time)
        hsv_last_frame_age = self._source_age(
            self.hsv_heartbeat_source_stamp_ns)
        hsv_heartbeat_fresh = hsv_heartbeat_is_fresh(
            hsv_heartbeat_age, hsv_last_frame_age,
            self.hsv_heartbeat_timeout, detection_fresh=detection_fresh)
        hsv_precheck_fresh, hsv_stale_elapsed = self.hsv_stale_grace.update(
            hsv_heartbeat_fresh, now_s)
        servo8_valid = (
            self.servo8_status is not None and self.servo8_status.valid and
            self._age(self.servo8_status_time) <= self.servo8_timeout and
            0.0 <= self.servo8_status.message_age_ms <= self.servo8_timeout * 1000.0)
        # Renk mesaji TRANSIENT_LOCAL oldugu icin eski bir bilinen renk elde
        # kalabilir. Komut kapisi/debug status ancak Servo8 status da taze ve
        # gecerliyse rengi biliniyor kabul etmelidir.
        color_known = servo8_valid and self.target_color_name != 'unknown'
        target = self._select_target(detection_fresh and servo8_valid)
        conflicting_target = select_conflicting_color_detection(
            self.detections, self.target_color_name, self.target_confidence)
        if not detection_fresh or not servo8_valid:
            conflicting_target = None
        camera_valid, camera_source, fx, cx = self._camera_model()

        side = 'unknown'
        raw_yaw_error_deg = 0.0
        filtered_yaw_error_deg = 0.0
        if self.enabled and target is not None and camera_valid:
            side = target_side_from_center(
                target.center_x, cx, self.center_deadband_px)
            raw_yaw_error_deg = yaw_error_from_camera(target.center_x, cx, fx)
            self.filtered_yaw_error_deg = filter_yaw(
                self.filtered_yaw_error_deg,
                raw_yaw_error_deg,
                self.yaw_filter_alpha)
            filtered_yaw_error_deg = self.filtered_yaw_error_deg
        else:
            # Son yaw topic'te takili kalmasin; yeni hedefte EMA temiz baslasin.
            self.filtered_yaw_error_deg = None
        self.yaw_pub.publish(Float32(data=float(raw_yaw_error_deg)))

        depth_estimate = self._depth_for_target(target, detection_fresh)
        matched_depth_age = (
            self._source_age(self.matched_depth_frame.stamp_ns)
            if self.matched_depth_frame is not None else math.inf)
        depth_age_ms = (
            matched_depth_age * 1000.0
            if math.isfinite(matched_depth_age) else -1.0)
        depth_fresh = (
            self.matched_depth_frame is not None and
            matched_depth_age <= self.max_depth_source_age and
            self.detection_depth_delta_s <= self.max_detection_depth_delta)

        now_s = self.get_clock().now().nanoseconds / 1e9
        if self.confirmation_processed_generation != self.detection_generation:
            self.confirmation_processed_generation = self.detection_generation
            valid_confirmation_sample = (
                target is not None and detection_fresh and depth_fresh and
                depth_estimate.valid and
                depth_estimate.sample_count >= self.min_depth_sample_count)
            if valid_confirmation_sample:
                self.confirmation.observe(
                    target, depth_estimate.raw_distance_m,
                    self.detection_source_stamp_ns / 1e9,
                    self.matched_depth_frame.stamp_ns / 1e9)
            else:
                if target is not None and detection_fresh:
                    # Visual identity and depth confidence are independent
                    # after acquisition.  Preserve the former; the production
                    # depth gate below still inhibits forward motion.
                    self.confirmation.maintain_visual(
                        target, self.detection_source_stamp_ns / 1e9)
                elif conflicting_target is not None:
                    self.confirmation.maintain_visual(
                        conflicting_target,
                        self.detection_source_stamp_ns / 1e9)
                elif target is None:
                    reason = 'no_matching_detection'
                    self.confirmation.miss(now_s, reason)
                elif not detection_fresh:
                    reason = 'detection_stale'
                    self.confirmation.miss(now_s, reason)
        confirmation_status = self.confirmation.status(now_s)
        confirmation_samples = self.confirmation.recent_samples()
        visual_lock_valid = effective_visual_lock(confirmation_status)
        control_target_lock = bool(
            visual_lock_valid and confirmation_status.depth_consistent)
        simulate_p3_requested = bool(self._param('simulate_p3_active'))
        simulation_allowed, simulation_activation_reason = (
            evaluate_diagnostic_simulation_gate(
                requested=simulate_p3_requested,
                debug_only=self.debug_only,
                command_allowed=False,
                enable_motion=False,
                enable_setpoint_publish=False,
                send_velocity=False,
                armed=self.armed,
                operator_override=self.operator_override,
                emergency=self.emergency))
        simulation_started, _simulation_stopped = (
            self.diagnostic_p3_lifecycle.set_active(
                simulate_p3_requested, now_s))
        reasons = ['debug_only_no_motion_command']
        if not self.enabled:
            reasons.append('node_disabled')
        if not servo8_valid:
            reasons.append('servo8_invalid')
        if not color_known:
            reasons.append('target_color_unknown')
        if not detection_fresh:
            reasons.append('detection_stale')
        elif target is None:
            reasons.append('target_not_found')
        if not camera_valid:
            reasons.append('camera_model_invalid')
        if camera_source != 'camera_info':
            reasons.append('camera_info_invalid')
        if not depth_fresh:
            reasons.append('depth_unsynced')
        elif not depth_estimate.valid:
            reasons.append('depth_invalid')
        if depth_estimate.valid and depth_estimate.sample_count < self.min_depth_sample_count:
            reasons.append('depth_sample_count_low')
        if not confirmation_status.confirmed:
            reasons.append('target_unconfirmed')
        if (confirmation_status.count >= self.confirmation.required_count and
                not confirmation_status.depth_consistent):
            reasons.append('depth_inconsistent')
        if not self.mavros_connected:
            reasons.append('mavros_disconnected')
        if self.operator_override:
            reasons.append('operator_override')
        if self.emergency:
            reasons.append('emergency')
        debug_states = (
            MissionState.STATE_PARKUR3_PRECHECK,
            MissionState.STATE_PARKUR3_GUIDED_READY,
            MissionState.STATE_PARKUR3_SEARCH,
            MissionState.STATE_PARKUR3_ALIGN,
            MissionState.STATE_PARKUR3_ATTACK,
            MissionState.STATE_PARKUR3_REACQUIRE,
            MissionState.STATE_PARKUR3_TERMINAL_ATTACK,
            MissionState.STATE_PARKUR3_IMPACT_CONFIRMED,
        )
        diagnostic_p3_active = (
            self.mission_state in debug_states or simulation_allowed)
        if not diagnostic_p3_active:
            reasons.append('wrong_state')

        proposal_inputs_valid = (
            self.enabled and servo8_valid and color_known and
            camera_source == 'camera_info' and self.mavros_connected and
            not self.operator_override and not self.emergency and
            diagnostic_p3_active)
        proposed_linear, proposed_yaw_rate, controller_state = (
            confirmed_dry_run_command(
                proposal_inputs_valid,
                confirmation_status.state,
                detection_fresh and target is not None,
                depth_fresh and depth_estimate.valid,
                confirmation_status.depth_consistent and
                confirmation_status.lock_maintenance_valid,
                confirmation_status.depth_median_m,
                filtered_yaw_error_deg,
                self.align_yaw_threshold,
                self.contact_distance,
                self.final_approach_distance,
                self.slowdown_distance,
                self.proposed_max_linear,
                self.proposed_final_linear,
                self.proposed_max_yaw,
                self.proposed_yaw_gain))

        p3_states = (
            MissionState.STATE_PARKUR3_PRECHECK,
            MissionState.STATE_PARKUR3_GUIDED_READY,
            MissionState.STATE_PARKUR3_SEARCH,
            MissionState.STATE_PARKUR3_ALIGN,
            MissionState.STATE_PARKUR3_ATTACK,
            MissionState.STATE_PARKUR3_REACQUIRE,
            MissionState.STATE_PARKUR3_TERMINAL_ATTACK,
            MissionState.STATE_PARKUR3_IMPACT_CONFIRMED,
        )
        real_p3_active = self.mission_state in p3_states
        # Emergency/override must visibly abort an explicitly requested
        # simulation. Other rejected gates remain safely P3_WAITING.
        rejected_abort = (
            simulate_p3_requested and
            (self.operator_override or self.emergency))
        depth_alive = (
            self.depth_time is not None and
            self._age(self.depth_time) <= self.depth_timeout)
        precheck_failures = []
        precheck_checks = (
            ('mavros_disconnected', self.mavros_connected),
            ('servo8_invalid', servo8_valid),
            ('target_color_unknown', color_known),
            ('camera_info_stale', camera_source == 'camera_info'),
            ('hsv_detector_stale', hsv_precheck_fresh),
            ('registered_depth_stale', depth_alive),
            ('operator_override', not self.operator_override),
            ('emergency', not self.emergency),
            ('not_debug_only', self.debug_only),
        )
        for failure, passed in precheck_checks:
            if not passed:
                precheck_failures.append(failure)
        precheck_ok = not precheck_failures
        bbox_area_ratio = (
            target.area / float(max(1, self.camera_width * self.camera_height))
            if target is not None else 0.0)
        pixel_error_x_norm = (
            (target.center_x - cx) / float(max(1, self.camera_width))
            if target is not None else 0.0)
        feedback = self.fcu_feedback
        actual_heading = (
            float(feedback.actual_heading_deg)
            if feedback is not None and feedback.heading_valid else math.nan)
        abort_reason = (
            'emergency' if self.emergency else
            'operator_override' if self.operator_override else
            'mavros_disconnected' if not self.mavros_connected else '')
        state_machine = (
            self.diagnostic_p3
            if simulate_p3_requested else self.production_p3)
        if simulation_started:
            p3_output = self.diagnostic_p3.snapshot(
                'diagnostic_simulation_started')
        else:
            p3_output = state_machine.update(
                now_s=now_s,
                active=(simulation_allowed or real_p3_active or
                        rejected_abort),
                precheck_ok=precheck_ok,
                target_detected=bool(detection_fresh and target is not None),
                target_locked=control_target_lock,
                yaw_error_deg=filtered_yaw_error_deg,
                depth_m=(depth_estimate.distance_m
                         if depth_fresh and depth_estimate.valid else -1.0),
                bbox_area_ratio=bbox_area_ratio,
                impact_motion_evidence=bool(
                    feedback is not None and
                    feedback.impact_motion_evidence),
                abort_reason=abort_reason,
                precheck_failure_reason=(
                    precheck_failures[0] if precheck_failures else ''),
                actual_heading_deg=actual_heading,
                pixel_error_x_norm=pixel_error_x_norm,
                depth_valid=bool(
                    depth_fresh and depth_estimate.valid and
                    confirmation_status.depth_consistent and
                    confirmation_status.lock_maintenance_valid))
        proposed_linear = p3_output.forward_mps
        proposed_yaw_rate = p3_output.yaw_rate_rps
        controller_state = p3_output.state

        real_motion_ready, real_motion_reasons = (
            evaluate_real_motion_readiness(
                mavros_connected=self.mavros_connected,
                armed=self.armed,
                actual_mode_guided=self.flight_mode.upper() == 'GUIDED',
                # Guidance bu sinyallere abone degil; kanitlanmadan true olamaz.
                gps_fresh=False,
                ekf_healthy=False,
                heading_fresh=False,
                servo8_valid=servo8_valid,
                target_confirmed=control_target_lock,
                depth_fresh_consistent=(
                    depth_fresh and depth_estimate.valid and
                    confirmation_status.depth_consistent),
                operator_override=self.operator_override,
                emergency=self.emergency,
                debug_only=True,
                command_allowed=False,
                enable_motion=False,
                enable_setpoint_publish=False))

        self.proposed_linear_pub.publish(
            Float32(data=float(proposed_linear)))
        self.proposed_yaw_pub.publish(
            Float32(data=float(proposed_yaw_rate)))
        self.controller_state_pub.publish(String(data=controller_state))

        now_msg = self.get_clock().now().to_msg()
        selected = Parkur3SelectedDetection()
        selected.header.stamp = now_msg
        selected.header.frame_id = 'parkur3_guidance'
        selected.target_color = self.target_color
        selected.target_color_name = self.target_color_name
        selected.detected = target is not None
        selected.target_side = side
        if target is not None:
            selected.class_name = target.class_name
            selected.confidence = float(target.confidence)
            selected.bbox_x1 = float(target.x1)
            selected.bbox_y1 = float(target.y1)
            selected.bbox_x2 = float(target.x2)
            selected.bbox_y2 = float(target.y2)
            selected.bbox_center_x = float(target.center_x)
            selected.bbox_center_y = float(target.center_y)
        self.selected_pub.publish(selected)

        status = Parkur3GuidanceStatus()
        status.header.stamp = now_msg
        status.header.frame_id = 'parkur3_guidance'
        status.debug_only = True
        status.command_allowed = False
        status.command_inhibit_reason = ';'.join(reasons)
        status.servo8_valid = servo8_valid
        status.servo8_pwm = (
            int(self.servo8_status.servo8_pwm) if self.servo8_status else 0)
        status.target_color = self.target_color
        status.target_color_name = self.target_color_name
        status.target_color_known = color_known
        status.detection_fresh = detection_fresh
        status.hsv_heartbeat_age_ms = float(
            hsv_heartbeat_age * 1000.0
            if math.isfinite(hsv_heartbeat_age) else -1.0)
        status.hsv_heartbeat_fresh = bool(hsv_heartbeat_fresh)
        status.hsv_last_frame_age_ms = float(
            hsv_last_frame_age * 1000.0
            if math.isfinite(hsv_last_frame_age) else -1.0)
        status.hsv_stale_elapsed_ms = float(hsv_stale_elapsed * 1000.0)
        status.hsv_freshness_timeout_ms = float(
            self.hsv_heartbeat_timeout * 1000.0)
        status.target_detected = target is not None
        status.target_side = side
        # Bu alan gercek CameraInfo mesajinin taze/gecerli oldugunu soyler;
        # fallback kullanilabilir olsa da CameraInfo varmis gibi raporlama.
        status.camera_info_valid = camera_source == 'camera_info'
        status.camera_model_source = camera_source
        status.camera_fx = float(fx)
        status.camera_cx = float(cx)
        status.yaw_error_deg = float(raw_yaw_error_deg)
        status.raw_yaw_error_deg = float(raw_yaw_error_deg)
        status.filtered_yaw_error_deg = float(filtered_yaw_error_deg)
        status.depth_valid = bool(depth_fresh and depth_estimate.valid)
        status.target_distance_m = float(
            depth_estimate.distance_m if status.depth_valid else -1.0)
        status.depth_age_ms = float(depth_age_ms)
        status.depth_valid_pixel_ratio = float(depth_estimate.valid_ratio)
        status.depth_sample_count = int(depth_estimate.sample_count)
        status.detection_age_ms = float(
            detection_source_age * 1000.0
            if math.isfinite(detection_source_age) else -1.0)
        status.servo8_age_ms = self._age_ms(self.servo8_status_time)
        status.target_locked = control_target_lock
        status.detection_confirm_count = int(confirmation_status.count)
        status.detection_miss_count = int(confirmation_status.miss_count)
        status.candidate_class = (
            confirmation_samples[-1].detection.class_name
            if confirmation_samples else '')
        status.candidate_confidences = [
            float(sample.detection.confidence) for sample in confirmation_samples]
        status.candidate_bbox_center_x = [
            float(sample.detection.center_x) for sample in confirmation_samples]
        status.candidate_bbox_center_y = [
            float(sample.detection.center_y) for sample in confirmation_samples]
        status.candidate_last_iou = float(confirmation_status.last_iou)
        status.candidate_center_delta = float(confirmation_status.center_delta)
        status.confirmation_depth_samples_m = [
            float(sample.distance_m) for sample in confirmation_samples]
        status.confirmation_depth_median_m = float(
            confirmation_status.depth_median_m)
        status.confirmation_depth_spread_m = float(
            confirmation_status.depth_spread_m)
        status.confirmation_depth_spread_ratio = float(
            confirmation_status.depth_spread_ratio)
        status.confirmation_depth_consistent = bool(
            confirmation_status.depth_consistent)
        status.target_confirmed = bool(confirmation_status.confirmed)
        status.target_loss_reason = confirmation_status.loss_reason
        if self.emergency:
            status.abort_reason = 'emergency'
        elif self.operator_override:
            status.abort_reason = 'operator_override'
        elif not self.enabled:
            status.abort_reason = 'node_disabled'
        else:
            status.abort_reason = p3_output.abort_reason
        status.actual_flight_mode = self.flight_mode
        status.actual_armed = self.armed
        status.simulate_p3_active = simulate_p3_requested
        status.simulation_activation_reason = simulation_activation_reason
        status.simulated_p3_state = p3_output.state
        status.production_p3_state = self.production_p3.state
        status.controller_state_source = (
            'diagnostic_simulation' if simulate_p3_requested
            else 'production')
        status.previous_p3_state = p3_output.previous_state
        status.p3_transition_reason = p3_output.reason
        status.would_request_guided = p3_output.request_guided
        status.guided_request_sent = False
        status.guided_feedback_received = (
            self.flight_mode.upper() == 'GUIDED')
        status.would_publish_motion = bool(
            p3_output.forward_mps or p3_output.yaw_rate_rps)
        status.motion_message_published = False
        status.would_request_hold = p3_output.request_hold
        status.hold_request_sent = False
        status.real_motion_ready = real_motion_ready
        status.real_motion_inhibit_reasons = real_motion_reasons
        status.search_step_index = int(p3_output.search_stage)
        status.search_heading_offset_deg = 0.0
        status.search_settle_remaining_s = 0.0
        status.target_seen_during_search_step = bool(target is not None)
        status.proposed_linear_speed = float(proposed_linear)
        status.proposed_yaw_rate = float(proposed_yaw_rate)
        status.controller_state = controller_state
        status.bbox_area_ratio = float(bbox_area_ratio)
        status.pixel_error_x = float(
            target.center_x - cx if target is not None else 0.0)
        status.target_age_s = float(
            detection_source_age if math.isfinite(detection_source_age) else -1.0)
        status.search_stage = int(p3_output.search_stage)
        status.search_phase = p3_output.search_phase
        status.search_reference_heading_deg = float(
            p3_output.search_reference_heading_deg
            if math.isfinite(p3_output.search_reference_heading_deg) else -1.0)
        status.search_target_heading_deg = float(
            p3_output.search_target_heading_deg
            if math.isfinite(p3_output.search_target_heading_deg) else -1.0)
        status.search_advance_distance_m = float(
            p3_output.search_advance_distance_m)
        status.search_advance_count = int(p3_output.search_advance_count)
        status.terminal_attack = bool(p3_output.terminal_attack)
        status.impact_candidate = bool(p3_output.impact_candidate)
        status.impact_confirmed = bool(p3_output.impact_confirmed)
        status.impact_motion_evidence = bool(
            feedback is not None and feedback.impact_motion_evidence)
        status.mavros_connected = self.mavros_connected
        status.armed = self.armed
        status.flight_mode = self.flight_mode
        status.operator_override_required_later = True
        status.note = (
            'DEBUG ONLY; no command publisher. '
            f'detection_source_age_ms={status.detection_age_ms:.1f}; '
            f'depth_delta_ms={self.detection_depth_delta_s * 1000.0:.1f}; '
            'Future motion stage must inhibit on operator override.')
        if target is not None:
            status.selected_class = target.class_name
            status.selected_confidence = float(target.confidence)
            status.bbox_center_x = float(target.center_x)
            status.bbox_center_y = float(target.center_y)
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = Parkur3GuidanceNode()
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
