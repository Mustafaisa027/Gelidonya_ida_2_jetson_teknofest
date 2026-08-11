import cv2
import numpy as np
from pathlib import Path
import re

import yaml

from yolo_jetson.zed_yolo_node import (
    HSVColorValidator,
    HSVConfig,
    HSVDetectorConfig,
    HSVDetector,
    format_detection,
)


def hsv_bgr(hue, saturation=255, value=255):
    pixel = np.uint8([[[hue, saturation, value]]])
    return tuple(int(channel) for channel in cv2.cvtColor(
        pixel, cv2.COLOR_HSV2BGR)[0, 0])


def frame_with_rect(color, bbox=(60, 40, 120, 140), shape=(180, 240, 3)):
    frame = np.full(shape, 255, dtype=np.uint8)
    x1, y1, x2, y2 = bbox
    cv2.rectangle(frame, (x1, y1), (x2 - 1, y2 - 1), color, -1)
    return frame


def detector(**overrides):
    validator = HSVColorValidator(HSVConfig(
        morph_open_px=1, morph_close_px=1))
    config = HSVDetectorConfig(**overrides)
    return HSVDetector(validator, config)


class MaskCallValidator(HSVColorValidator):
    def __init__(self):
        super().__init__(HSVConfig(morph_open_px=1, morph_close_px=1))
        self.mask_calls = []

    def color_mask(self, frame, class_name):
        self.mask_calls.append(class_name)
        return super().color_mask(frame, class_name)


def detector_with_mask_spy():
    validator = MaskCallValidator()
    return HSVDetector(validator, HSVDetectorConfig()), validator


def test_active_node_has_no_model_construction_or_inference_path():
    source = Path(__file__).parents[1] / 'yolo_jetson' / 'zed_yolo_node.py'
    text = source.read_text(encoding='utf-8')
    assert 'model.predict' not in text
    assert 'from ultralytics' not in text
    assert 'YOLO(' not in text
    assert 'detector_mode' not in text


def test_full_frame_red_both_hue_bands_and_green_are_candidates():
    subject = detector()
    assert subject.candidates(frame_with_rect(hsv_bgr(0)), 'red')
    assert subject.candidates(frame_with_rect(hsv_bgr(175)), 'red')
    assert subject.candidates(frame_with_rect(hsv_bgr(60)), 'green')


def test_gray_is_not_green():
    subject = detector()
    gray = frame_with_rect(hsv_bgr(60, saturation=10, value=120))
    assert subject.candidates(gray, 'green') == []


def test_compact_black_is_candidate_but_shadow_and_noise_are_rejected():
    subject = detector()
    compact = np.full((180, 240, 3), 255, dtype=np.uint8)
    cv2.circle(compact, (120, 90), 28, (5, 5, 5), -1)
    assert subject.candidates(compact, 'black')

    shadow = np.zeros((180, 240, 3), dtype=np.uint8)
    assert subject.candidates(shadow, 'black') == []

    noise = np.full((180, 240, 3), 255, dtype=np.uint8)
    cv2.circle(noise, (120, 90), 4, (0, 0, 0), -1)
    assert subject.candidates(noise, 'black') == []


def test_three_similar_frames_confirm_red_and_score_fits_legacy_payload():
    subject = detector()
    frame = frame_with_rect(hsv_bgr(0))
    first = subject.process(frame, 'red', 1.0)
    second = subject.process(frame, 'red', 1.1)
    third = subject.process(frame, 'red', 1.2)
    assert not first.detected and first.confirm_count == 1
    assert not second.detected and second.confirm_count == 2
    assert third.detected and third.confirm_count == 3
    assert 0.0 <= third.score <= 1.0
    payload = format_detection('red', third.score, third.candidate.bbox)
    assert payload.startswith('class=red, conf=')


def test_black_requires_four_similar_frames():
    subject = detector()
    frame = np.full((180, 240, 3), 255, dtype=np.uint8)
    cv2.circle(frame, (120, 90), 28, (5, 5, 5), -1)
    results = [subject.process(frame, 'black', 1.0 + index * 0.1)
               for index in range(4)]
    assert not any(result.detected for result in results[:3])
    assert results[3].detected


def test_center_jump_and_bbox_scale_jump_reset_confirmation():
    subject = detector(max_center_jump_ratio=0.05)
    first = frame_with_rect(hsv_bgr(0), (30, 40, 70, 120))
    jumped = frame_with_rect(hsv_bgr(0), (170, 40, 210, 120))
    assert subject.process(first, 'red', 1.0).confirm_count == 1
    assert subject.process(jumped, 'red', 1.1).confirm_count == 1

    subject = detector(max_bbox_scale_ratio=1.5)
    small = frame_with_rect(hsv_bgr(0), (80, 60, 120, 120))
    large = frame_with_rect(hsv_bgr(0), (60, 30, 150, 150))
    assert subject.process(small, 'red', 2.0).confirm_count == 1
    assert subject.process(large, 'red', 2.1).confirm_count == 1


def test_missing_frame_immediately_resets_and_does_not_republish_bbox():
    subject = detector()
    frame = frame_with_rect(hsv_bgr(0))
    for index in range(3):
        result = subject.process(frame, 'red', 1.0 + index * 0.1)
    assert result.detected
    missing = subject.process(
        np.full_like(frame, 255), 'red', 1.4)
    assert not missing.detected
    assert missing.candidate is None
    assert missing.confirm_count == 0


def test_unknown_required_target_produces_no_candidate():
    subject = detector()
    result = subject.process(frame_with_rect(hsv_bgr(0)), 'unknown', 1.0)
    assert not result.detected
    assert result.candidate is None


def test_thin_long_bottom_tail_is_trimmed_to_compact_body():
    subject = detector(tail_min_rows=20, tail_row_fill_ratio=0.18)
    frame = np.full((240, 320, 3), 255, dtype=np.uint8)
    red = hsv_bgr(0)
    cv2.rectangle(frame, (120, 45), (199, 139), red, -1)
    cv2.rectangle(frame, (157, 140), (162, 224), red, -1)
    candidates = subject.candidates(frame, 'red')
    assert candidates
    x1, y1, x2, y2 = candidates[0].bbox
    assert x1 <= 120 and x2 >= 200
    assert y1 <= 45 and 135 <= y2 <= 145


def test_normal_tall_buoy_is_not_trimmed():
    subject = detector(tail_min_rows=20, tail_row_fill_ratio=0.18)
    frame = frame_with_rect(
        hsv_bgr(0), bbox=(120, 30, 170, 190), shape=(240, 320, 3))
    candidate = subject.candidates(frame, 'red')[0]
    assert candidate.bbox[1] <= 30
    assert candidate.bbox[3] >= 190


def test_bottom_touch_candidate_is_penalized_and_height_is_bounded():
    subject = detector(
        roi_bottom_ratio=1.0, bottom_touch_penalty=0.20,
        max_bbox_height_ratio=0.85)
    compact = frame_with_rect(
        hsv_bgr(0), bbox=(40, 80, 100, 160), shape=(200, 300, 3))
    touching = frame_with_rect(
        hsv_bgr(0), bbox=(40, 120, 100, 200), shape=(200, 300, 3))
    compact_candidate = subject.candidates(compact, 'red')[0]
    touching_candidate = subject.candidates(touching, 'red')[0]
    assert touching_candidate.bottom_touch
    assert subject._score(touching_candidate, touching.shape) < \
        subject._score(compact_candidate, compact.shape)


def test_previous_large_hd720_red_buoy_is_accepted():
    subject = detector()
    frame = frame_with_rect(
        hsv_bgr(0), bbox=(140, 100, 430, 640), shape=(720, 1280, 3))
    candidate = subject.candidates(frame, 'red')[0]
    assert candidate.bbox == (140, 100, 430, 640)
    assert subject.last_diagnostics.accepted_candidates == 1


def test_long_hd720_buoy_at_height_ratio_point_75_is_not_rejected():
    subject = detector()
    frame = frame_with_rect(
        hsv_bgr(0), bbox=(500, 90, 720, 630), shape=(720, 1280, 3))
    candidate = subject.candidates(frame, 'red')[0]
    assert candidate.height_ratio == 0.75
    assert not candidate.height_exceeded


def test_roi_bottom_touch_and_tall_bbox_are_penalties_not_rejections():
    subject = detector(
        roi_bottom_ratio=0.95, max_bbox_height_ratio=0.85,
        bottom_touch_penalty=0.10)
    frame = frame_with_rect(
        hsv_bgr(0), bbox=(140, 36, 430, 684), shape=(720, 1280, 3))
    candidate = subject.candidates(frame, 'red')[0]
    assert candidate.bottom_touch
    assert candidate.height_exceeded
    assert subject.last_diagnostics.rejected_height_ratio == 1
    assert subject.last_diagnostics.rejected_bottom_touch == 1
    assert subject.last_diagnostics.accepted_candidates == 1
    assert 0.0 <= subject._score(candidate, frame.shape) <= 1.0


def test_tail_trim_failure_falls_back_to_original_component(monkeypatch):
    subject = detector()
    frame = frame_with_rect(
        hsv_bgr(0), bbox=(140, 100, 430, 640), shape=(720, 1280, 3))
    monkeypatch.setattr(
        subject, '_trim_tail', lambda mask: np.zeros_like(mask))
    candidate = subject.candidates(frame, 'red')[0]
    assert candidate.bbox == (140, 100, 430, 640)


def test_yaml_and_node_hsv_parameter_contracts_match_exactly():
    root = Path(__file__).parents[2]
    source = (root / 'yolo_jetson' / 'yolo_jetson' /
              'zed_yolo_node.py').read_text(encoding='utf-8')
    params = yaml.safe_load(
        (root / 'mission_control' / 'config' /
         'mission_params.yaml').read_text(encoding='utf-8'))
    yaml_hsv = {
        name for name in params['zed_yolo_node']['ros__parameters']
        if name.startswith('hsv_')}
    declared_hsv = set(re.findall(r"'(hsv_[^']+)':", source))
    read_hsv = set(re.findall(r"value\('(hsv_[^']+)'\)", source))
    assert yaml_hsv == declared_hsv
    assert yaml_hsv == read_hsv


def test_each_commanded_color_calls_only_its_own_mask():
    colors = {
        'red': hsv_bgr(0),
        'green': hsv_bgr(60),
        'black': (5, 5, 5),
    }
    for commanded, bgr in colors.items():
        subject, validator = detector_with_mask_spy()
        subject.candidates(frame_with_rect(bgr), commanded)
        assert validator.mask_calls == [commanded]


def test_mismatched_red_and_green_objects_produce_no_candidate():
    subject = detector()
    assert subject.candidates(
        frame_with_rect(hsv_bgr(60)), 'red') == []
    assert subject.candidates(
        frame_with_rect(hsv_bgr(0)), 'green') == []


def test_yellow_object_is_ignored_for_every_commanded_color():
    yellow = frame_with_rect(hsv_bgr(30))
    for commanded in ('red', 'green', 'black'):
        assert detector().candidates(yellow, commanded) == []


def test_detection_payload_class_is_always_the_commanded_color():
    colors = {
        'red': hsv_bgr(0),
        'green': hsv_bgr(60),
        'black': (5, 5, 5),
    }
    for commanded, bgr in colors.items():
        subject = detector()
        frame = frame_with_rect(bgr)
        results = [subject.process(frame, commanded, 1.0 + 0.1 * index)
                   for index in range(4)]
        detected = next(result for result in results if result.detected)
        payload = format_detection(
            commanded, detected.score, detected.candidate.bbox)
        assert payload.startswith(f'class={commanded},')


def test_active_source_has_no_yellow_class_or_parameter():
    source = Path(__file__).parents[1] / 'yolo_jetson' / 'zed_yolo_node.py'
    text = source.read_text(encoding='utf-8').lower()
    assert 'yellow' not in text
    assert 'auto_color' not in text
