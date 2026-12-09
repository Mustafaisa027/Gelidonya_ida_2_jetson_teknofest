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

    def black_masks(self, frame):
        self.mask_calls.append('black')
        return super().black_masks(frame)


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


def test_black_target_like_compact_component_is_accepted():
    subject = detector()
    frame = np.full((720, 1280, 3), 255, dtype=np.uint8)
    cv2.ellipse(frame, (640, 380), (85, 120), 0, 0, 360, (5, 5, 5), -1)
    candidate = subject.candidates(frame, 'black')[0]
    assert candidate.contour_area > subject.config.black_min_contour_area_px
    assert candidate.score >= subject.config.black_min_score


def test_black_v2_accepts_target_on_bright_and_medium_backgrounds():
    subject = detector()
    bright = np.full((240, 320, 3), 230, dtype=np.uint8)
    cv2.circle(bright, (160, 120), 34, (100, 100, 100), -1)
    bright_candidate = subject.candidates(bright, 'black')[0]
    assert bright_candidate.median_v == 100.0
    assert bright_candidate.local_contrast >= 100.0

    medium = np.full((240, 320, 3), 145, dtype=np.uint8)
    cv2.circle(medium, (160, 120), 34, (75, 75, 75), -1)
    medium_candidate = subject.candidates(medium, 'black')[0]
    assert medium_candidate.median_v == 75.0
    assert medium_candidate.local_contrast >= 60.0


def test_black_target_with_bright_reflection_hole_is_accepted():
    subject = detector()
    frame = np.full((240, 320, 3), 220, dtype=np.uint8)
    cv2.circle(frame, (160, 120), 42, (30, 30, 30), -1)
    cv2.circle(frame, (150, 108), 9, (210, 210, 210), -1)
    candidate = subject.candidates(frame, 'black')[0]
    assert candidate.bbox == (118, 78, 203, 163)
    assert candidate.score >= subject.config.black_min_score


def test_black_v3_groups_large_grooved_specular_target_logically():
    subject = detector()
    frame = np.full((720, 1280, 3), 220, dtype=np.uint8)
    cv2.rectangle(frame, (490, 220), (790, 540), (65, 65, 65), -1)
    for y in (285, 355, 425, 485):
        cv2.rectangle(frame, (490, y), (790, y + 9),
                      (190, 190, 190), -1)
    for x, y, radius in (
            (550, 255, 12), (620, 330, 15), (710, 390, 11),
            (575, 465, 14), (735, 510, 10)):
        cv2.circle(frame, (x, y), radius, (205, 205, 205), -1)

    candidates = subject.candidates(frame, 'black')
    assert len(candidates) == 1
    candidate = candidates[0]
    assert candidate.bbox[0] <= 490 and candidate.bbox[2] >= 790
    assert candidate.bbox[1] <= 220 and candidate.bbox[3] >= 540
    assert subject.last_diagnostics.raw_mask_components > 1
    assert subject.last_diagnostics.grouped_components == 1
    assert subject.validator.last_black_v_threshold == 115
    assert subject.validator.last_black_weak_v_threshold == 150


def test_uniform_gray_has_no_black_seed_and_no_candidate():
    subject = detector()
    frame = np.full((720, 1280, 3), 140, dtype=np.uint8)
    assert subject.candidates(frame, 'black') == []
    assert subject.last_diagnostics.raw_mask_components == 0


def test_large_black_beats_small_dark_corner_and_corner_alone_never_confirms():
    subject = detector()
    frame = np.full((720, 1280, 3), 220, dtype=np.uint8)
    cv2.rectangle(frame, (0, 36), (41, 99), (25, 25, 25), -1)
    cv2.ellipse(frame, (640, 380), (105, 135), 0, 0, 360,
                (55, 55, 55), -1)
    candidates = subject.candidates(frame, 'black')
    assert candidates
    assert candidates[0].center[0] > 500

    corner_only = np.full((720, 1280, 3), 220, dtype=np.uint8)
    cv2.rectangle(corner_only, (0, 36), (41, 99), (25, 25, 25), -1)
    results = [subject.process(corner_only, 'black', 2.0 + index * 0.1)
               for index in range(4)]
    assert not any(result.detected for result in results)


def test_whole_dark_frame_and_large_low_contrast_shadow_are_rejected():
    subject = detector(roi_top_ratio=0.0, roi_bottom_ratio=1.0)
    assert subject.candidates(
        np.full((240, 320, 3), 35, dtype=np.uint8), 'black') == []
    assert subject.last_diagnostics.rejected_large_area == 1

    shadow = np.full((300, 400, 3), 90, dtype=np.uint8)
    cv2.ellipse(shadow, (200, 160), (145, 95), 0, 0, 360,
                (65, 65, 65), -1)
    assert subject.candidates(shadow, 'black') == []
    assert subject.last_diagnostics.rejected_low_score == 1


def test_black_live_sized_border_connected_dark_region_is_rejected():
    subject = detector()
    frame = np.full((720, 1280, 3), 255, dtype=np.uint8)
    cv2.rectangle(frame, (0, 220), (789, 683), (5, 5, 5), -1)
    assert subject.candidates(frame, 'black') == []
    assert subject.last_diagnostics.rejected_border_touch == 1


def test_black_35_by_16_false_positive_is_rejected():
    subject = detector()
    frame = frame_with_rect(
        (5, 5, 5), bbox=(200, 113, 235, 129), shape=(720, 1280, 3))
    assert subject.candidates(frame, 'black') == []
    assert subject.last_diagnostics.rejected_small_area == 1


def test_black_shadow_like_low_fill_irregular_component_is_rejected():
    subject = detector()
    frame = np.full((300, 400, 3), 255, dtype=np.uint8)
    points = np.array([
        [100, 80], [300, 80], [300, 95], [125, 95],
        [125, 220], [100, 220],
    ], dtype=np.int32)
    cv2.fillPoly(frame, [points], (5, 5, 5))
    assert subject.candidates(frame, 'black') == []
    assert subject.last_diagnostics.rejected_low_score == 1


def test_confirmed_black_target_may_briefly_continue_at_image_border():
    subject = detector(roi_bottom_ratio=1.0)
    interior = frame_with_rect(
        (5, 5, 5), bbox=(10, 70, 60, 130), shape=(200, 300, 3))
    for index in range(4):
        result = subject.process(interior, 'black', 1.0 + 0.1 * index)
    assert result.detected
    touching = frame_with_rect(
        (5, 5, 5), bbox=(0, 70, 50, 130), shape=(200, 300, 3))
    continued = subject.process(touching, 'black', 1.4)
    assert continued.detected
    assert continued.candidate.border_touch


def test_target_like_black_may_start_track_while_touching_border():
    subject = detector(roi_bottom_ratio=1.0)
    frame = frame_with_rect(
        (25, 25, 25), bbox=(0, 70, 50, 130), shape=(200, 300, 3))
    candidate = subject.candidates(frame, 'black')[0]
    assert candidate.border_touch
    assert candidate.score >= subject.config.black_min_score


def test_black_edge_topology_distinguishes_image_and_roi_edges():
    subject = detector()
    topology = subject._edge_topology(
        (853, 345, 1280, 684), 1280, 720, 36, 684, 2)
    assert topology['touch_image_right']
    assert topology['touch_roi_bottom']
    assert not topology['touch_image_bottom']
    assert topology['edge_touch_count'] == 2
    assert topology['dual_edge_touch']
    assert topology['edge_truncated']


def test_black_right_and_left_roi_bottom_background_cannot_start_track():
    for bbox in ((853, 345, 1280, 684), (0, 345, 427, 684)):
        subject = detector()
        frame = frame_with_rect(
            (25, 25, 25), bbox=bbox, shape=(720, 1280, 3))
        assert subject.candidates(frame, 'black') == []
        rejected = subject.last_diagnostics.best_black
        assert rejected['dual_edge_touch']
        assert rejected['touch_roi_bottom']
        assert rejected['reject_reason'] == 'rejected_border_touch'


def test_black_single_edge_partial_target_remains_allowed():
    subject = detector()
    frame = frame_with_rect(
        (25, 25, 25), bbox=(0, 250, 220, 520), shape=(720, 1280, 3))
    candidate = subject.candidates(frame, 'black')[0]
    assert candidate.touch_image_left
    assert not candidate.touch_roi_bottom
    assert not candidate.dual_edge_touch


def test_border_ring_coverage_reduces_contrast_and_area_evidence():
    center_subject = detector()
    center = frame_with_rect(
        (25, 25, 25), bbox=(500, 250, 720, 520), shape=(720, 1280, 3))
    center_candidate = center_subject.candidates(center, 'black')[0]

    edge_subject = detector()
    edge = frame_with_rect(
        (25, 25, 25), bbox=(0, 420, 420, 684), shape=(720, 1280, 3))
    assert edge_subject.candidates(edge, 'black') == []
    edge_candidate = edge_subject.last_diagnostics.best_black
    assert edge_candidate['ring_coverage_ratio'] < \
        center_candidate.ring_coverage_ratio
    assert edge_candidate['contrast_score'] < center_candidate.contrast_score
    assert edge_candidate['area_score'] <= \
        edge_subject.config.black_edge_area_score_cap


def test_confirmed_black_cannot_handoff_to_right_roi_bottom_background():
    subject = detector()
    target = np.full((720, 1280, 3), 220, dtype=np.uint8)
    cv2.ellipse(target, (620, 490), (205, 195), 0, 0, 360,
                (45, 45, 45), -1)
    results = [subject.process(target, 'black', 1.0 + index * 0.1)
               for index in range(4)]
    assert results[-1].detected

    background = frame_with_rect(
        (25, 25, 25), bbox=(493, 421, 1280, 684),
        shape=(720, 1280, 3))
    handoff = subject.process(background, 'black', 1.4)
    assert not handoff.detected
    assert handoff.candidate is None
    assert handoff.confirm_count == 0
    again = subject.process(background, 'black', 1.5)
    assert not again.detected
    assert again.candidate is None


def test_black_center_target_confidence_is_high_after_four_frames():
    subject = detector()
    frame = np.full((720, 1280, 3), 220, dtype=np.uint8)
    cv2.rectangle(frame, (414, 288), (831, 683), (45, 45, 45), -1)
    for y in (360, 440, 520):
        cv2.rectangle(frame, (414, y), (831, y + 8),
                      (190, 190, 190), -1)
    results = [subject.process(frame, 'black', 2.0 + index * 0.1)
               for index in range(4)]
    assert results[-1].detected
    assert results[-1].score >= 0.90
    assert results[-1].candidate.center[0] > 600


def test_red_and_green_center_targets_confirm_in_three_frames():
    for color_name, color in (('red', hsv_bgr(0)), ('green', hsv_bgr(60))):
        subject = detector()
        frame = frame_with_rect(color)
        results = [subject.process(frame, color_name, 3.0 + index * 0.1)
                   for index in range(3)]
        assert not any(result.detected for result in results[:2])
        assert results[2].detected


def test_red_and_green_keep_shared_geometry_thresholds():
    subject = detector()
    defaults = HSVConfig()
    assert subject.config.confirm_frames == 3
    assert subject.validator.config.red_h1_min == 0
    assert subject.validator.config.red_h1_max == 10
    assert subject.validator.config.red_h2_min == 170
    assert subject.validator.config.red_h2_max == 180
    assert subject.validator.config.red_s_min == 90
    assert subject.validator.config.red_v_min == 50
    assert subject.validator.config.green_h_min == 35
    assert subject.validator.config.green_h_max == 90
    assert subject.validator.config.green_s_min == 60
    assert subject.validator.config.green_v_min == 35
    assert defaults.morph_open_px == 3
    assert defaults.morph_close_px == 5
    small_bbox = (200, 113, 235, 129)
    assert subject.candidates(frame_with_rect(
        hsv_bgr(0), small_bbox, (720, 1280, 3)), 'red')
    assert subject.candidates(frame_with_rect(
        hsv_bgr(60), small_bbox, (720, 1280, 3)), 'green')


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
    dryrun_params = yaml.safe_load(
        (root / 'mission_control' / 'config' /
         'mission_params_dryrun.yaml').read_text(encoding='utf-8'))
    yaml_hsv = {
        name for name in params['zed_hsv_node']['ros__parameters']
        if name.startswith('hsv_')}
    declared_hsv = set(re.findall(r"'(hsv_[^']+)':", source))
    read_hsv = set(re.findall(r"value\('(hsv_[^']+)'\)", source))
    assert yaml_hsv == declared_hsv
    assert yaml_hsv == read_hsv
    assert (params['zed_hsv_node']['ros__parameters'] ==
            dryrun_params['zed_hsv_node']['ros__parameters'])
    installed = (Path(__file__).parents[3] / 'install' / 'mission_control' /
                 'share' / 'mission_control' / 'config' /
                 'mission_params.yaml')
    if installed.exists():
        installed_params = yaml.safe_load(installed.read_text(encoding='utf-8'))
        assert (params['zed_hsv_node']['ros__parameters'] ==
                installed_params['zed_hsv_node']['ros__parameters'])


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


def test_black_debug_topics_are_publish_only_and_not_control_inputs():
    source = Path(__file__).parents[1] / 'yolo_jetson' / 'zed_yolo_node.py'
    text = source.read_text(encoding='utf-8')
    assert "'/hsv/debug_black_mask'" in text
    assert "'/hsv/debug_black_candidates'" in text
    assert "'/hsv/debug_black_strong_mask'" in text
    assert "'/hsv/debug_black_weak_mask'" in text
    assert "'/hsv/debug_black_grouped_mask'" in text
    assert "encoding='mono8'" in text
    assert 'debug_black_mask_pub.publish(mask_msg)' in text


def test_black_grouping_does_not_transitively_collapse_adversarial_chain():
    subject = detector()
    value = np.full((180, 520), 210, dtype=np.uint8)
    mask = np.zeros_like(value)
    # Every neighbour is within the legacy 24 px gap.  The end members are
    # nevertheless separate objects and the combined envelope is not compact.
    for x in (20, 66, 112, 158, 204, 250, 296, 342, 388, 434):
        cv2.rectangle(mask, (x, 65), (x + 21, 105), 255, -1)
        value[65:106, x:x + 22] = 70
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    groups = subject._group_black_contours(contours, value)

    assert len(contours) == 10
    assert len(groups) > 1
    assert max(len(group) for group in groups) < len(contours)
    assert max(subject._group_envelope(group)['bbox_area'] for group in groups) \
        < 0.50 * mask.size


def test_black_live_scene_target_survives_one_hundred_clutter_components():
    subject = detector()
    frame = np.full((720, 1280, 3), 190, dtype=np.uint8)

    # Live-like logical target: dark ribs separated by bright grooves, with
    # weak-black panels and specular holes above the strong threshold.
    cv2.rectangle(frame, (950, 260), (1249, 569), (128, 128, 128), -1)
    for y in range(266, 566, 38):
        cv2.rectangle(frame, (958, y), (1241, y + 25), (72, 72, 72), -1)
    for x, y in ((990, 290), (1090, 370), (1180, 455), (1025, 520)):
        cv2.circle(frame, (x, y), 9, (185, 185, 185), -1)

    # 120 independent/clustering-prone dark details. Neighbouring items form
    # short <=24 px chains, but may not bridge the entire scene into one group.
    for index in range(120):
        row, column = divmod(index, 20)
        x = 18 + column * 42 + (row % 2) * 5
        y = 55 + row * 92
        cv2.rectangle(frame, (x, y), (x + 12, y + 17), (65, 65, 65), -1)

    candidates = subject.candidates(frame, 'black')

    assert subject.last_diagnostics.raw_mask_components >= 100
    assert subject.last_diagnostics.grouped_components > 1
    assert candidates
    target = max(candidates, key=lambda item: item.bbox_area)
    x1, y1, x2, y2 = target.bbox
    assert 930 <= x1 <= 970
    assert 240 <= y1 <= 280
    assert 1230 <= x2 <= 1260
    assert 550 <= y2 <= 590
    assert target.bbox_area_ratio < 0.20
    assert subject.last_diagnostics.max_group_bbox_ratio < 0.60
