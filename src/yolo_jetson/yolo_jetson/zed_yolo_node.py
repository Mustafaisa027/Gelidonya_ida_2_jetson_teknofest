import math
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)

from sensor_msgs.msg import Image
from std_msgs.msg import Header, String
from cv_bridge import CvBridge
from mission_interfaces.msg import Servo8ColorStatus, TargetColor

SUPPORTED_TARGET_COLORS = (
    TargetColor.BLACK, TargetColor.GREEN, TargetColor.RED)

TARGET_COLOR_NAMES = {
    TargetColor.BLACK: 'black',
    TargetColor.GREEN: 'green',
    TargetColor.RED: 'red',
}
TARGET_NAME_COLORS = {
    name: color for color, name in TARGET_COLOR_NAMES.items()
}


@dataclass(frozen=True)
class TargetSelection:
    color: int = TargetColor.UNKNOWN
    color_name: str = 'unknown'
    source: str = 'REQUIRED_MISSING'


def resolve_target_selection(
        live_color, live_received, live_valid,
        require_target_color, fallback_color):
    """Canli renk/fallback politikasini deterministik olarak uygula."""
    live_color = int(live_color)
    fallback_color = int(fallback_color)
    supported_live = live_received and live_color in SUPPORTED_TARGET_COLORS
    if supported_live and live_valid:
        color = live_color
        source = 'LIVE'
    elif (not require_target_color and
          fallback_color in SUPPORTED_TARGET_COLORS):
        color = fallback_color
        if supported_live:
            source = 'LIVE_STALE_FALLBACK'
        elif live_received:
            source = 'LIVE_INVALID_FALLBACK'
        else:
            source = 'FALLBACK'
    else:
        return TargetSelection()
    return TargetSelection(
        color=color,
        color_name=TARGET_COLOR_NAMES[color],
        source=source)


def servo8_live_color_valid(
        target_color, target_received, status_valid, decoded_color,
        status_receive_time_s, status_message_age_ms, timeout_s, now_s):
    """Servo8 renk/status eslesmesinin taze ve guvenilir oldugunu denetle."""
    if not target_received or status_receive_time_s is None:
        return False
    receive_age_s = float(now_s) - float(status_receive_time_s)
    timeout_s = max(0.0, float(timeout_s))
    return (
        bool(status_valid) and
        0.0 <= receive_age_s <= timeout_s and
        0.0 <= float(status_message_age_ms) <= timeout_s * 1000.0 and
        int(decoded_color) == int(target_color) and
        int(target_color) in SUPPORTED_TARGET_COLORS)


@dataclass(frozen=True)
class HSVConfig:
    """ROS'tan doldurulan HSV dogrulama/takip ayarlari."""

    enabled: bool = True
    red_h1_min: int = 0
    red_h1_max: int = 10
    red_h2_min: int = 170
    red_h2_max: int = 180
    red_s_min: int = 90
    red_v_min: int = 50
    green_h_min: int = 35
    green_h_max: int = 90
    green_s_min: int = 60
    green_v_min: int = 35
    black_s_max: int = 255
    black_v_max: int = 70
    min_color_ratio: float = 0.12
    min_black_ratio: float = 0.20
    black_max_color_ratio: float = 0.85
    morph_open_px: int = 3
    morph_close_px: int = 5
    min_solidity: float = 0.45
    min_bbox_area_px: int = 64


@dataclass(frozen=True)
class HSVValidation:
    valid: bool = False
    matched: bool = False
    color_ratio: float = 0.0
    solidity: float = 0.0
    contour_area_ratio: float = 0.0
    bbox: tuple = None


@dataclass(frozen=True)
class HSVDetectorConfig:
    min_contour_area_px: float = 250.0
    max_contour_area_ratio: float = 0.35
    min_aspect_ratio: float = 0.20
    max_aspect_ratio: float = 3.50
    min_solidity: float = 0.45
    min_color_ratio: float = 0.18
    roi_top_ratio: float = 0.05
    roi_bottom_ratio: float = 0.95
    max_candidates: int = 10
    confirm_frames: int = 3
    black_confirm_frames: int = 4
    max_center_jump_ratio: float = 0.20
    max_bbox_scale_ratio: float = 2.0
    candidate_timeout_s: float = 1.0
    tail_trim_enabled: bool = True
    tail_row_fill_ratio: float = 0.10
    tail_min_rows: int = 35
    bottom_touch_penalty: float = 0.10
    max_bbox_height_ratio: float = 0.95


@dataclass(frozen=True)
class HSVContourCandidate:
    bbox: tuple
    contour_area: float
    bbox_area: float
    color_ratio: float
    solidity: float
    aspect_ratio: float
    center: tuple
    bottom_touch: bool = False
    height_ratio: float = 0.0
    height_exceeded: bool = False
    score: float = 0.0


@dataclass(frozen=True)
class HSVDetectorResult:
    detected: bool = False
    candidate: object = None
    score: float = 0.0
    candidate_count: int = 0
    confirm_count: int = 0


@dataclass
class HSVFilterDiagnostics:
    raw_mask_components: int = 0
    rejected_small_area: int = 0
    rejected_large_area: int = 0
    rejected_aspect: int = 0
    rejected_solidity: int = 0
    rejected_color_ratio: int = 0
    rejected_height_ratio: int = 0
    rejected_after_tail_trim: int = 0
    rejected_bottom_touch: int = 0
    accepted_candidates: int = 0
    largest_rejected: object = None

    def add(self, other):
        for name in (
                'raw_mask_components', 'rejected_small_area',
                'rejected_large_area', 'rejected_aspect',
                'rejected_solidity', 'rejected_color_ratio',
                'rejected_height_ratio', 'rejected_after_tail_trim',
                'rejected_bottom_touch', 'accepted_candidates'):
            setattr(self, name, getattr(self, name) + getattr(other, name))
        rejected = other.largest_rejected
        if (rejected is not None and
                (self.largest_rejected is None or
                 rejected['area'] > self.largest_rejected['area'])):
            self.largest_rejected = dict(rejected)


def clamp_bbox(bbox, image_shape, min_area_px):
    """BBox'i goruntuye kirp; gecersiz/kucuk kutuda fail-closed don."""
    if image_shape is None or len(image_shape) < 2 or bbox is None:
        return None
    height, width = int(image_shape[0]), int(image_shape[1])
    if width <= 0 or height <= 0 or len(bbox) != 4:
        return None
    values = [float(value) for value in bbox]
    if not all(math.isfinite(value) for value in values):
        return None
    x1, y1, x2, y2 = values
    x1 = max(0, min(width, int(math.floor(x1))))
    y1 = max(0, min(height, int(math.floor(y1))))
    x2 = max(0, min(width, int(math.ceil(x2))))
    y2 = max(0, min(height, int(math.ceil(y2))))
    if x2 <= x1 or y2 <= y1:
        return None
    if (x2 - x1) * (y2 - y1) < max(1, int(min_area_px)):
        return None
    return x1, y1, x2, y2


def format_detection(class_name, confidence, bbox):
    """Parkur3 guidance'in mevcut String sozlesmesini uret."""
    x1, y1, x2, y2 = bbox
    cx = int((x1 + x2) / 2)
    cy = int((y1 + y2) / 2)
    return (
        f'class={class_name}, conf={confidence:.2f}, '
        f'bbox=({int(x1)},{int(y1)},{int(x2)},{int(y2)}), '
        f'center=({cx},{cy})')


class HSVColorValidator:
    """Bir goruntu ROI'sinde hedef renk ve seklini dogrular."""

    def __init__(self, config):
        self.config = config

    @staticmethod
    def _color_name(class_name):
        name = str(class_name).strip().lower()
        for color in ('red', 'green', 'black'):
            if name == color or name == f'{color} buoy':
                return color
        return None

    @staticmethod
    def _kernel(size):
        size = max(0, int(size))
        if size <= 1:
            return None
        return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))

    def _mask(self, hsv, color):
        cfg = self.config
        if color == 'red':
            low = cv2.inRange(
                hsv, (cfg.red_h1_min, cfg.red_s_min, cfg.red_v_min),
                (cfg.red_h1_max, 255, 255))
            high = cv2.inRange(
                hsv, (cfg.red_h2_min, cfg.red_s_min, cfg.red_v_min),
                (cfg.red_h2_max, 255, 255))
            return cv2.bitwise_or(low, high)
        if color == 'green':
            return cv2.inRange(
                hsv, (cfg.green_h_min, cfg.green_s_min, cfg.green_v_min),
                (cfg.green_h_max, 255, 255))
        if color == 'black':
            return cv2.inRange(
                hsv, (0, 0, 0),
                (180, cfg.black_s_max, cfg.black_v_max))
        return None

    def color_mask(self, frame, class_name):
        """BGR goruntu icin morphology uygulanmis hedef renk maskesi."""
        if (not self.config.enabled or frame is None or frame.ndim != 3 or
                self._color_name(class_name) is None):
            return None
        try:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = self._mask(hsv, self._color_name(class_name))
        except cv2.error:
            return None
        if mask is None:
            return None
        open_kernel = self._kernel(self.config.morph_open_px)
        close_kernel = self._kernel(self.config.morph_close_px)
        if open_kernel is not None:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_kernel)
        if close_kernel is not None:
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_kernel)
        return mask

    def validate(self, frame, class_name, bbox):
        cfg = self.config
        if not cfg.enabled or frame is None or frame.ndim != 3:
            return HSVValidation()
        color = self._color_name(class_name)
        clipped = clamp_bbox(bbox, frame.shape, cfg.min_bbox_area_px)
        if color is None or clipped is None:
            return HSVValidation()
        x1, y1, x2, y2 = clipped
        roi = frame[y1:y2, x1:x2]
        if roi.size == 0:
            return HSVValidation()
        mask = self.color_mask(roi, color)
        if mask is None:
            return HSVValidation()

        bbox_area = float(mask.shape[0] * mask.shape[1])
        color_ratio = float(cv2.countNonZero(mask)) / bbox_area
        contours, _hierarchy = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return HSVValidation(
                valid=True, color_ratio=color_ratio, bbox=clipped)
        contour = max(contours, key=cv2.contourArea)
        contour_area = float(cv2.contourArea(contour))
        hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
        solidity = contour_area / hull_area if hull_area > 0.0 else 0.0
        contour_area_ratio = contour_area / bbox_area
        rx, ry, rw, rh = cv2.boundingRect(contour)
        contour_bbox = (x1 + rx, y1 + ry, x1 + rx + rw, y1 + ry + rh)
        minimum_ratio = (
            cfg.min_black_ratio if color == 'black'
            else cfg.min_color_ratio)
        matched = (
            color_ratio >= minimum_ratio and
            solidity >= cfg.min_solidity)
        # Butun ROI'yi kaplayan koyu alan hedef degil, golge kabul edilir.
        if color == 'black' and color_ratio > cfg.black_max_color_ratio:
            matched = False
        return HSVValidation(
            valid=True, matched=matched, color_ratio=color_ratio,
            solidity=solidity, contour_area_ratio=contour_area_ratio,
            bbox=contour_bbox)


class HSVDetector:
    """Tam goruntude aday uretir; zamansal onay olmadan hedef yayinlamaz."""

    def __init__(self, validator, config):
        self.validator = validator
        self.config = config
        self.last_diagnostics = HSVFilterDiagnostics()
        self.reset()

    def reset(self):
        self.previous = None
        self.confirm_count = 0
        self.last_candidate_time_s = None
        self.target_color = None

    @staticmethod
    def _scale_ratio(first, second):
        first_area = max(1.0, float(first.bbox_area))
        second_area = max(1.0, float(second.bbox_area))
        return max(first_area, second_area) / min(first_area, second_area)

    @staticmethod
    def _center_delta(first, second, image_shape):
        diagonal = max(
            1.0, math.hypot(float(image_shape[1]), float(image_shape[0])))
        return math.hypot(
            first.center[0] - second.center[0],
            first.center[1] - second.center[1]) / diagonal

    def _trim_tail(self, component_mask):
        """Ince ve uzun alt yansima kuyrugunu ana govdeyi koruyarak kes."""
        cfg = self.config
        if not cfg.tail_trim_enabled or component_mask.size == 0:
            return component_mask
        rows, columns = component_mask.shape
        if rows < cfg.tail_min_rows or columns <= 0:
            return component_mask
        fill = np.count_nonzero(component_mask, axis=1) / float(columns)
        occupied = np.flatnonzero(fill > 0.0)
        if occupied.size == 0:
            return component_mask
        first, last = int(occupied[0]), int(occupied[-1])
        low = fill < max(0.0, min(1.0, cfg.tail_row_fill_ratio))
        run_start = None
        trim_at = None
        for row in range(first + 1, last + 1):
            if low[row]:
                run_start = row if run_start is None else run_start
                if row - run_start + 1 >= cfg.tail_min_rows:
                    body_rows = fill[first:run_start]
                    if body_rows.size and np.max(body_rows) >= (
                            2.0 * cfg.tail_row_fill_ratio):
                        trim_at = run_start
                        break
            else:
                run_start = None
        if trim_at is None:
            return component_mask
        trimmed = component_mask.copy()
        trimmed[trim_at:, :] = 0
        original_pixels = cv2.countNonZero(component_mask)
        trimmed_pixels = cv2.countNonZero(trimmed)
        minimum_pixels = max(
            float(self.config.min_contour_area_px),
            0.40 * float(original_pixels))
        if trimmed_pixels < minimum_pixels:
            return component_mask
        contours, _hierarchy = cv2.findContours(
            trimmed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        largest_area = (
            cv2.contourArea(max(contours, key=cv2.contourArea))
            if contours else 0.0)
        if largest_area < self.config.min_contour_area_px:
            return component_mask
        return trimmed

    @staticmethod
    def _component_metrics(contour, top, image_height, mask):
        x, y, width, height = cv2.boundingRect(contour)
        bbox_area = float(max(1, width * height))
        area = float(cv2.contourArea(contour))
        aspect = float(width) / float(max(1, height))
        hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
        solidity = area / hull_area if hull_area > 0.0 else 0.0
        color_ratio = (
            float(cv2.countNonZero(mask[y:y + height, x:x + width])) /
            bbox_area)
        return {
            'area': area,
            'bbox': (x, y + top, x + width, y + top + height),
            'aspect': aspect,
            'solidity': solidity,
            'color_ratio': color_ratio,
            'height_ratio': height / float(max(1, image_height)),
        }

    @staticmethod
    def _record_rejection(diagnostics, reason, metrics):
        setattr(diagnostics, reason, getattr(diagnostics, reason) + 1)
        rejected = dict(metrics)
        rejected['reject_reason'] = reason
        if (diagnostics.largest_rejected is None or
                rejected['area'] > diagnostics.largest_rejected['area']):
            diagnostics.largest_rejected = rejected

    def candidates(self, frame, color_name):
        diagnostics = HSVFilterDiagnostics()
        self.last_diagnostics = diagnostics
        if frame is None or frame.ndim != 3:
            return []
        height, width = frame.shape[:2]
        cfg = self.config
        top = int(round(height * min(1.0, max(0.0, cfg.roi_top_ratio))))
        bottom = int(round(
            height * min(1.0, max(cfg.roi_top_ratio, cfg.roi_bottom_ratio))))
        if bottom <= top or width <= 0:
            return []
        roi = frame[top:bottom, :]
        mask = self.validator.color_mask(roi, color_name)
        if mask is None:
            return []
        count, labels, stats, _centroids = cv2.connectedComponentsWithStats(
            mask, connectivity=8)
        diagnostics.raw_mask_components = max(0, count - 1)
        image_area = float(width * height)
        found = []
        for label in range(1, count):
            sx, sy, sw, sh, pixels = stats[label]
            if pixels < cfg.min_contour_area_px:
                metrics = {
                    'area': float(pixels),
                    'bbox': (sx, sy + top, sx + sw, sy + top + sh),
                    'aspect': sw / float(max(1, sh)),
                    'solidity': 0.0,
                    'color_ratio': pixels / float(max(1, sw * sh)),
                    'height_ratio': sh / float(max(1, height)),
                }
                self._record_rejection(
                    diagnostics, 'rejected_small_area', metrics)
                continue
            component = np.zeros((sh, sw), dtype=np.uint8)
            component[labels[sy:sy + sh, sx:sx + sw] == label] = 255
            original_component = component
            trimmed_component = self._trim_tail(component)
            original_pixels = cv2.countNonZero(original_component)
            trimmed_pixels = cv2.countNonZero(trimmed_component)
            if (trimmed_pixels < cfg.min_contour_area_px or
                    trimmed_pixels < 0.40 * original_pixels):
                component = original_component
            else:
                component = trimmed_component
            contours, _hierarchy = cv2.findContours(
                component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                metrics = {
                    'area': float(pixels),
                    'bbox': (sx, sy + top, sx + sw, sy + top + sh),
                    'aspect': sw / float(max(1, sh)),
                    'solidity': 0.0, 'color_ratio': 0.0,
                    'height_ratio': sh / float(max(1, height)),
                }
                self._record_rejection(
                    diagnostics, 'rejected_after_tail_trim', metrics)
                continue
            contour = max(contours, key=cv2.contourArea)
            contour[:, 0, 0] += sx
            contour[:, 0, 1] += sy
            contour_area = float(cv2.contourArea(contour))
            metrics = self._component_metrics(contour, top, height, mask)
            if contour_area < cfg.min_contour_area_px:
                reason = (
                    'rejected_after_tail_trim'
                    if component is not original_component
                    else 'rejected_small_area')
                self._record_rejection(diagnostics, reason, metrics)
                continue
            if contour_area / image_area > cfg.max_contour_area_ratio:
                self._record_rejection(
                    diagnostics, 'rejected_large_area', metrics)
                continue
            x, y, bbox_width, bbox_height = cv2.boundingRect(contour)
            if bbox_width <= 0 or bbox_height <= 0:
                self._record_rejection(
                    diagnostics, 'rejected_after_tail_trim', metrics)
                continue
            bbox_area = float(bbox_width * bbox_height)
            aspect = float(bbox_width) / float(bbox_height)
            if not cfg.min_aspect_ratio <= aspect <= cfg.max_aspect_ratio:
                self._record_rejection(
                    diagnostics, 'rejected_aspect', metrics)
                continue
            hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
            solidity = contour_area / hull_area if hull_area > 0.0 else 0.0
            color_ratio = (
                float(cv2.countNonZero(mask[y:y + bbox_height,
                                            x:x + bbox_width])) /
                bbox_area)
            if solidity < cfg.min_solidity:
                self._record_rejection(
                    diagnostics, 'rejected_solidity', metrics)
                continue
            if color_ratio < cfg.min_color_ratio:
                self._record_rejection(
                    diagnostics, 'rejected_color_ratio', metrics)
                continue
            global_y = y + top
            bottom_touch = y + bbox_height >= mask.shape[0] - 1
            height_ratio = bbox_height / float(height)
            height_exceeded = height_ratio > cfg.max_bbox_height_ratio
            diagnostics.rejected_height_ratio += int(height_exceeded)
            diagnostics.rejected_bottom_touch += int(bottom_touch)
            bbox = (
                x, global_y, x + bbox_width, global_y + bbox_height)
            center = (
                x + bbox_width / 2.0,
                global_y + bbox_height / 2.0)
            found.append(HSVContourCandidate(
                bbox=bbox, contour_area=contour_area,
                bbox_area=bbox_area, color_ratio=color_ratio,
                solidity=solidity, aspect_ratio=aspect, center=center,
                bottom_touch=bottom_touch, height_ratio=height_ratio,
                height_exceeded=height_exceeded))
            diagnostics.accepted_candidates += 1
        found.sort(key=lambda item: item.contour_area, reverse=True)
        return found[:max(1, int(cfg.max_candidates))]

    def _score(self, candidate, frame_shape):
        height, width = frame_shape[:2]
        edge_distance = min(
            candidate.center[0], width - candidate.center[0],
            candidate.center[1], height - candidate.center[1])
        edge_score = min(1.0, max(0.0, edge_distance / max(1.0, 0.15 * width)))
        continuity = 0.5
        size_score = 0.5
        if self.previous is not None:
            center_delta = self._center_delta(
                candidate, self.previous, frame_shape)
            continuity = max(
                0.0, 1.0 - center_delta /
                max(0.001, self.config.max_center_jump_ratio))
            scale = self._scale_ratio(candidate, self.previous)
            size_score = max(
                0.0, 1.0 - (scale - 1.0) /
                max(0.001, self.config.max_bbox_scale_ratio - 1.0))
        score = (
            0.35 * min(1.0, candidate.color_ratio) +
            0.25 * min(1.0, candidate.solidity) +
            0.20 * continuity + 0.10 * size_score + 0.10 * edge_score)
        if candidate.bottom_touch:
            score -= max(0.0, self.config.bottom_touch_penalty)
        if candidate.height_exceeded:
            excess = candidate.height_ratio - self.config.max_bbox_height_ratio
            score -= min(0.20, max(0.0, excess))
        return min(1.0, max(0.0, score))

    def process(self, frame, color_name, now_s):
        color_name = str(color_name).strip().lower()
        if color_name not in ('red', 'green', 'black'):
            self.reset()
            return HSVDetectorResult()
        if self.target_color != color_name:
            self.reset()
            self.target_color = color_name
        candidates = self.candidates(frame, color_name)
        if not candidates:
            self.reset()
            return HSVDetectorResult(candidate_count=0)
        if (self.last_candidate_time_s is not None and
                float(now_s) - self.last_candidate_time_s >
                self.config.candidate_timeout_s):
            self.reset()
            self.target_color = color_name

        scored = [
            (self._score(candidate, frame.shape), candidate)
            for candidate in candidates]
        _score, selected = max(scored, key=lambda item: item[0])
        similar = self.previous is not None
        if similar:
            similar = (
                self._center_delta(selected, self.previous, frame.shape) <=
                self.config.max_center_jump_ratio and
                self._scale_ratio(selected, self.previous) <=
                self.config.max_bbox_scale_ratio)
        self.confirm_count = self.confirm_count + 1 if similar else 1
        self.previous = selected
        self.last_candidate_time_s = float(now_s)
        required = (
            self.config.black_confirm_frames if color_name == 'black'
            else self.config.confirm_frames)
        temporal = min(1.0, self.confirm_count / float(max(1, required)))
        quality = min(1.0, max(0.0, 0.80 * _score + 0.20 * temporal))
        detected = self.confirm_count >= max(1, int(required))
        return HSVDetectorResult(
            detected=detected, candidate=selected, score=quality,
            candidate_count=len(candidates),
            confirm_count=self.confirm_count)


class LatestFrameSlot:
    """Tek elemanli, overwrite eden thread-safe goruntu slotu."""

    def __init__(self):
        self._condition = threading.Condition()
        self._latest = None
        self._closed = False

    def put(self, msg):
        with self._condition:
            overwritten = self._latest is not None
            self._latest = msg
            self._condition.notify()
            return overwritten

    def take(self):
        with self._condition:
            while self._latest is None and not self._closed:
                self._condition.wait()
            if self._closed:
                return None
            msg = self._latest
            self._latest = None
            return msg

    def close(self):
        with self._condition:
            self._closed = True
            self._latest = None
            self._condition.notify_all()


class ZedHSVNode(Node):
    def __init__(self):
        super().__init__('zed_yolo_node')

        self.declare_parameter(
            'image_topic',
            '/zed/zed_node/rgb/color/rect/image'
        )
        self.declare_parameter('publish_annotated', True)
        self.declare_parameter('show', False)
        self.declare_parameter('process_every_n_frames', 2)
        self.declare_parameter('metrics_period_s', 5.0)
        self.declare_parameter('servo8_color_topic', '/servo8/target_color')
        self.declare_parameter('servo8_status_topic', '/servo8/status')
        self.declare_parameter('servo8_timeout_s', 5.0)
        self.declare_parameter('require_target_color', False)
        self.declare_parameter('fallback_target_color', 'red')
        hsv_detector_defaults = {
            'hsv_only_min_contour_area_px': 250,
            'hsv_only_max_contour_area_ratio': 0.35,
            'hsv_only_min_aspect_ratio': 0.20,
            'hsv_only_max_aspect_ratio': 3.50,
            'hsv_only_min_solidity': 0.45,
            'hsv_only_min_color_ratio': 0.18,
            'hsv_only_roi_top_ratio': 0.05,
            'hsv_only_roi_bottom_ratio': 0.95,
            'hsv_only_max_candidates': 10,
            'hsv_only_confirm_frames': 3,
            'hsv_only_black_confirm_frames': 4,
            'hsv_only_max_center_jump_ratio': 0.20,
            'hsv_only_max_bbox_scale_ratio': 2.0,
            'hsv_only_candidate_timeout_s': 1.0,
            'hsv_tail_trim_enabled': True,
            'hsv_tail_row_fill_ratio': 0.10,
            'hsv_tail_min_rows': 35,
            'hsv_bottom_touch_penalty': 0.10,
            'hsv_max_bbox_height_ratio': 0.95,
        }
        for name, value in hsv_detector_defaults.items():
            self.declare_parameter(name, value)
        hsv_defaults = {
            'hsv_enabled': True,
            'hsv_red_h1_min': 0,
            'hsv_red_h1_max': 10,
            'hsv_red_h2_min': 170,
            'hsv_red_h2_max': 180,
            'hsv_red_s_min': 90,
            'hsv_red_v_min': 50,
            'hsv_green_h_min': 35,
            'hsv_green_h_max': 90,
            'hsv_green_s_min': 60,
            'hsv_green_v_min': 35,
            'hsv_black_s_max': 255,
            'hsv_black_v_max': 70,
            'hsv_min_color_ratio': 0.12,
            'hsv_min_black_ratio': 0.20,
            'hsv_black_max_color_ratio': 0.85,
            'hsv_morph_open_px': 3,
            'hsv_morph_close_px': 5,
            'hsv_min_solidity': 0.45,
            'hsv_min_bbox_area_px': 64,
        }
        for name, value in hsv_defaults.items():
            self.declare_parameter(name, value)

        self.image_topic = self.get_parameter('image_topic').value
        self.publish_annotated = bool(
            self.get_parameter('publish_annotated').value)
        self.show = bool(self.get_parameter('show').value)
        self.process_every_n_frames = int(
            self.get_parameter('process_every_n_frames').value
        )
        self.metrics_period_s = max(
            1.0, float(self.get_parameter('metrics_period_s').value))
        self.servo8_timeout_s = max(
            0.1, float(self.get_parameter('servo8_timeout_s').value))
        self.require_target_color = bool(
            self.get_parameter('require_target_color').value)
        fallback_name = str(
            self.get_parameter('fallback_target_color').value).strip().lower()
        self.fallback_target_color = TARGET_NAME_COLORS.get(
            fallback_name, TargetColor.UNKNOWN)
        if self.fallback_target_color == TargetColor.UNKNOWN:
            self.get_logger().error(
                f'Gecersiz fallback_target_color={fallback_name}; '
                'fallback fail-closed olacak')
        self.hsv_validator = HSVColorValidator(self._hsv_config())
        self.hsv_detector = HSVDetector(
            self.hsv_validator, self._hsv_detector_config())
        self.bridge = CvBridge()

        self.frame_count = 0
        self.processed_count = 0
        self.receive_count = 0
        self.detection_count = 0
        self.no_detection_count = 0
        self.overwritten_count = 0
        self.candidate_total = 0
        self.filter_diagnostics = HSVFilterDiagnostics()
        self.latency_total_s = 0.0
        self.latency_count = 0
        self.first_source_stamp_ns = None
        self.last_source_stamp_ns = None
        self.last_time = time.monotonic()
        self._frame_slot = LatestFrameSlot()
        self.target_color = TargetColor.UNKNOWN
        self.target_color_received = False
        self.servo8_status_valid = False
        self.servo8_decoded_color = TargetColor.UNKNOWN
        self.servo8_message_age_ms = -1.0
        self.servo8_status_receive_time = None
        self._last_logged_target_selection = None

        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        state_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        # ZED image topic'i BEST_EFFORT (sensor) QoS ile yayinlar. Aboneligi de
        # sensor QoS yapmazsak baglanti kurulmaz ve detector kare almaz
        # -> Parkur-3 tespiti calismaz (ros2-robotics: qos-mismatch /
        # default-qos-for-sensors). Dogrula:
        #   ros2 topic info /zed/zed_node/rgb/color/rect/image --verbose
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            image_qos
        )
        self.create_subscription(
            TargetColor,
            str(self.get_parameter('servo8_color_topic').value),
            self.target_color_callback,
            state_qos,
        )
        self.create_subscription(
            Servo8ColorStatus,
            str(self.get_parameter('servo8_status_topic').value),
            self.servo8_status_callback,
            state_qos,
        )

        self.detection_pub = self.create_publisher(
            String,
            '/yolo/detections',
            10
        )

        # Mevcut String arayuzunu bozmadan, islenen kaynak RGB
        # zaman damgasini Parkur-3 guidance'a paralel aktar.
        self.detection_stamp_pub = self.create_publisher(
            Header,
            '/yolo/detection_stamp',
            10
        )

        self.annotated_pub = self.create_publisher(
            Image,
            '/yolo/annotated_image',
            10
        )

        self.get_logger().info(f'Listening image topic: {self.image_topic}')
        self.get_logger().info('Permanent detector architecture: HSV')
        self.get_logger().info('Publishing detections: /yolo/detections')
        self.get_logger().info(
            'Publishing annotated image: /yolo/annotated_image')
        self._log_target_selection(self._target_selection())

        # Tek worker + tek slot: isleme surerken gelen ara kareler kuyruga
        # dizilmez; yalniz en yeni bekleyen kare korunur.
        self._worker = threading.Thread(
            target=self._detector_worker,
            name='zed_hsv_detector',
            daemon=True,
        )
        self._worker.start()

    def _hsv_config(self):
        def value(name):
            return self.get_parameter(name).value

        return HSVConfig(
            enabled=bool(value('hsv_enabled')),
            red_h1_min=int(value('hsv_red_h1_min')),
            red_h1_max=int(value('hsv_red_h1_max')),
            red_h2_min=int(value('hsv_red_h2_min')),
            red_h2_max=int(value('hsv_red_h2_max')),
            red_s_min=int(value('hsv_red_s_min')),
            red_v_min=int(value('hsv_red_v_min')),
            green_h_min=int(value('hsv_green_h_min')),
            green_h_max=int(value('hsv_green_h_max')),
            green_s_min=int(value('hsv_green_s_min')),
            green_v_min=int(value('hsv_green_v_min')),
            black_s_max=int(value('hsv_black_s_max')),
            black_v_max=int(value('hsv_black_v_max')),
            min_color_ratio=float(value('hsv_min_color_ratio')),
            min_black_ratio=float(value('hsv_min_black_ratio')),
            black_max_color_ratio=float(
                value('hsv_black_max_color_ratio')),
            morph_open_px=int(value('hsv_morph_open_px')),
            morph_close_px=int(value('hsv_morph_close_px')),
            min_solidity=float(value('hsv_min_solidity')),
            min_bbox_area_px=max(
                1, int(value('hsv_min_bbox_area_px'))))

    def _hsv_detector_config(self):
        def value(name):
            return self.get_parameter(name).value

        return HSVDetectorConfig(
            min_contour_area_px=float(
                value('hsv_only_min_contour_area_px')),
            max_contour_area_ratio=float(
                value('hsv_only_max_contour_area_ratio')),
            min_aspect_ratio=float(value('hsv_only_min_aspect_ratio')),
            max_aspect_ratio=float(value('hsv_only_max_aspect_ratio')),
            min_solidity=float(value('hsv_only_min_solidity')),
            min_color_ratio=float(value('hsv_only_min_color_ratio')),
            roi_top_ratio=float(value('hsv_only_roi_top_ratio')),
            roi_bottom_ratio=float(value('hsv_only_roi_bottom_ratio')),
            max_candidates=max(1, int(value('hsv_only_max_candidates'))),
            confirm_frames=max(1, int(value('hsv_only_confirm_frames'))),
            black_confirm_frames=max(
                1, int(value('hsv_only_black_confirm_frames'))),
            max_center_jump_ratio=float(
                value('hsv_only_max_center_jump_ratio')),
            max_bbox_scale_ratio=max(
                1.0, float(value('hsv_only_max_bbox_scale_ratio'))),
            candidate_timeout_s=max(
                0.0, float(value('hsv_only_candidate_timeout_s'))),
            tail_trim_enabled=bool(value('hsv_tail_trim_enabled')),
            tail_row_fill_ratio=float(value('hsv_tail_row_fill_ratio')),
            tail_min_rows=max(1, int(value('hsv_tail_min_rows'))),
            bottom_touch_penalty=float(value('hsv_bottom_touch_penalty')),
            max_bbox_height_ratio=float(
                value('hsv_max_bbox_height_ratio')))

    def target_color_callback(self, msg):
        new_color = int(msg.color)
        if new_color != self.target_color:
            self.hsv_detector.reset()
        self.target_color = new_color
        self.target_color_received = True
        self._log_target_selection(self._target_selection())

    def servo8_status_callback(self, msg):
        self.servo8_status_valid = bool(msg.valid)
        self.servo8_decoded_color = int(msg.decoded_color)
        self.servo8_message_age_ms = float(msg.message_age_ms)
        self.servo8_status_receive_time = time.monotonic()
        self._log_target_selection(self._target_selection())

    def _target_selection(self, now_s=None):
        now_s = time.monotonic() if now_s is None else float(now_s)
        live_valid = servo8_live_color_valid(
            target_color=self.target_color,
            target_received=self.target_color_received,
            status_valid=self.servo8_status_valid,
            decoded_color=self.servo8_decoded_color,
            status_receive_time_s=self.servo8_status_receive_time,
            status_message_age_ms=self.servo8_message_age_ms,
            timeout_s=self.servo8_timeout_s,
            now_s=now_s)
        return resolve_target_selection(
            live_color=self.target_color,
            live_received=self.target_color_received,
            live_valid=live_valid,
            require_target_color=self.require_target_color,
            fallback_color=self.fallback_target_color)

    def _log_target_selection(self, selection):
        selection_key = (selection.source, selection.color)
        if selection_key == self._last_logged_target_selection:
            return
        self._last_logged_target_selection = selection_key
        self.get_logger().info(
            f'target_color_source={selection.source} '
            f'selected_target_color={selection.color_name}')

    def image_callback(self, msg):
        self.receive_count += 1
        self.frame_count += 1

        stamp_ns = (
            int(msg.header.stamp.sec) * 1_000_000_000 +
            int(msg.header.stamp.nanosec))
        if stamp_ns > 0:
            if self.first_source_stamp_ns is None:
                self.first_source_stamp_ns = stamp_ns
            self.last_source_stamp_ns = stamp_ns

        if self.frame_count % self.process_every_n_frames != 0:
            return

        if self._frame_slot.put(msg):
            self.overwritten_count += 1

    def _detector_worker(self):
        while rclpy.ok():
            msg = self._frame_slot.take()
            if msg is None:
                return
            self._process_image(msg)

    def _process_image(self, msg):
        """Tek worker thread'inde bir RGB karesini isle ve sonucu yayinla."""

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge conversion error: {e}')
            return

        target_selection = self._target_selection()
        self._log_target_selection(target_selection)
        detections_text = []
        hsv_result = HSVDetectorResult()
        processing_time_s = time.monotonic()
        if target_selection.color == TargetColor.UNKNOWN:
            self.hsv_detector.reset()
        else:
            hsv_result = self.hsv_detector.process(
                frame, target_selection.color_name, processing_time_s)
            self.filter_diagnostics.add(
                self.hsv_detector.last_diagnostics)
            if hsv_result.detected:
                detections_text.append(format_detection(
                    target_selection.color_name, hsv_result.score,
                    hsv_result.candidate.bbox))
        self.candidate_total += hsv_result.candidate_count

        detection_msg = String()

        if detections_text:
            detection_msg.data = ' | '.join(detections_text)
            self.detection_count += 1
        else:
            detection_msg.data = 'no_detection'
            self.no_detection_count += 1

        # Stamp once yayinlanir. Guidance, daha once kullanilmis bir stamp'i
        # yeniden kabul etmeyerek String sonucunu dogru kaynak kareyle esler.
        source_header = Header()
        source_header.stamp = msg.header.stamp
        source_header.frame_id = msg.header.frame_id
        self.detection_stamp_pub.publish(source_header)
        self.detection_pub.publish(detection_msg)

        if self.publish_annotated or self.show:
            annotated = frame.copy()
            lines = [
                'DETECTOR=HSV',
                f'target_source={target_selection.source}',
                f'commanded_color={target_selection.color_name}',
                f'active_mask={target_selection.color_name}',
                f'candidates={hsv_result.candidate_count} '
                f'confirm_count={hsv_result.confirm_count}',
                'RAW COMPONENTS='
                f'{self.hsv_detector.last_diagnostics.raw_mask_components}',
                'ACCEPTED='
                f'{self.hsv_detector.last_diagnostics.accepted_candidates}',
            ]
            for index, line in enumerate(lines):
                cv2.putText(
                    annotated, line, (12, 24 + index * 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0),
                    2, cv2.LINE_AA)
            candidate = hsv_result.candidate
            if candidate is not None:
                x1, y1, x2, y2 = candidate.bbox
                box_color = (
                    (0, 255, 0) if hsv_result.detected else (0, 165, 255))
                cv2.rectangle(annotated, (x1, y1), (x2, y2), box_color, 2)
                detail = (
                    f'HSV_SCORE={hsv_result.score:.2f} '
                    f'ratio={candidate.color_ratio:.2f} '
                    f'solidity={candidate.solidity:.2f} '
                    f'center=({candidate.center[0]:.0f},'
                    f'{candidate.center[1]:.0f})')
                cv2.putText(
                    annotated, detail, (x1, max(88, y1 - 7)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, box_color, 1,
                    cv2.LINE_AA)

            rejected = self.hsv_detector.last_diagnostics.largest_rejected
            if rejected is not None:
                rx1, ry1, rx2, ry2 = rejected['bbox']
                cv2.rectangle(
                    annotated, (rx1, ry1), (rx2, ry2), (0, 255, 255), 1)
                rejected_lines = [
                    f"REJECT={rejected['reject_reason']}",
                    f"area={rejected['area']:.0f} bbox={rejected['bbox']}",
                    f"aspect={rejected['aspect']:.2f} "
                    f"solidity={rejected['solidity']:.2f}",
                    f"color_ratio={rejected['color_ratio']:.2f} "
                    f"height_ratio={rejected['height_ratio']:.2f}",
                ]
                for index, line in enumerate(rejected_lines):
                    cv2.putText(
                        annotated, line, (12, 132 + index * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255),
                        1, cv2.LINE_AA)

            if self.publish_annotated:
                annotated_msg = self.bridge.cv2_to_imgmsg(
                    annotated,
                    encoding='bgr8'
                )
                annotated_msg.header = msg.header
                self.annotated_pub.publish(annotated_msg)

            if self.show:
                cv2.imshow('ZED HSV', annotated)
                cv2.waitKey(1)

        # FPS: gercekten islenen kare sayisini say.
        # Onceki hesap 'process_every_n_frames / dt' idi; dt ~1 sn oldugu icin
        # sonuc her zaman ~2.0 cikiyor ve gercek hizi olcmuyordu.
        self.processed_count += 1
        source_stamp_ns = (
            int(msg.header.stamp.sec) * 1_000_000_000 +
            int(msg.header.stamp.nanosec))
        if source_stamp_ns > 0:
            latency_s = max(
                0.0,
                (self.get_clock().now().nanoseconds - source_stamp_ns) / 1e9)
            self.latency_total_s += latency_s
            self.latency_count += 1
        now = time.monotonic()
        dt = now - self.last_time
        if dt >= self.metrics_period_s:
            receive_fps = self.receive_count / dt
            processed_fps = self.processed_count / dt
            source_span_s = (
                (self.last_source_stamp_ns - self.first_source_stamp_ns) / 1e9
                if self.first_source_stamp_ns is not None and
                self.last_source_stamp_ns is not None and
                self.last_source_stamp_ns > self.first_source_stamp_ns
                else 0.0)
            source_fps = (
                (self.receive_count - 1) / source_span_s
                if source_span_s > 0.0 and self.receive_count > 1 else 0.0)
            latency_ms = (
                1000.0 * self.latency_total_s / self.latency_count
                if self.latency_count else -1.0)
            candidate_avg = (
                self.candidate_total / float(self.processed_count)
                if self.processed_count else 0.0)
            self.get_logger().info(
                f'HSV DETECTOR {dt:.1f}s | '
                f'source={source_fps:.1f} FPS '
                f'receive={receive_fps:.1f} FPS '
                f'processed={processed_fps:.1f} FPS '
                f'sensor_to_detection_avg={latency_ms:.1f} ms '
                f'target_color_source={target_selection.source} '
                f'overwritten={self.overwritten_count} '
                f'detection={self.detection_count} '
                f'no_detection={self.no_detection_count} '
                f'candidate_avg={candidate_avg:.2f}')
            filters = self.filter_diagnostics
            self.get_logger().info(
                'HSV FILTERS | '
                f'raw_mask_components={filters.raw_mask_components} '
                f'rejected_small_area={filters.rejected_small_area} '
                f'rejected_large_area={filters.rejected_large_area} '
                f'rejected_aspect={filters.rejected_aspect} '
                f'rejected_solidity={filters.rejected_solidity} '
                f'rejected_color_ratio={filters.rejected_color_ratio} '
                f'rejected_height_ratio={filters.rejected_height_ratio} '
                f'rejected_after_tail_trim='
                f'{filters.rejected_after_tail_trim} '
                f'rejected_bottom_touch={filters.rejected_bottom_touch} '
                f'accepted_candidates={filters.accepted_candidates}')
            self.processed_count = 0
            self.receive_count = 0
            self.detection_count = 0
            self.no_detection_count = 0
            self.overwritten_count = 0
            self.candidate_total = 0
            self.filter_diagnostics = HSVFilterDiagnostics()
            self.latency_total_s = 0.0
            self.latency_count = 0
            self.first_source_stamp_ns = None
            self.last_source_stamp_ns = None
            self.last_time = now

    def destroy_node(self):
        self._frame_slot.close()
        worker = getattr(self, '_worker', None)
        if worker is not None and worker.is_alive():
            worker.join(timeout=5.0)
            if worker.is_alive():
                self.get_logger().warn(
                    'HSV worker 5 saniyede kapanmadi; '
                    'process kapanisi devam ediyor')
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ZedHSVNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # rclpy.ok() kontrolu olmadan cift shutdown RCLError firlatir
        # (ros2-robotics: no-shutdown-handler). Ctrl+C'de launch zaten
        # context'i kapatiyor; guard olmadan dugum hata ile oluyordu.
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
