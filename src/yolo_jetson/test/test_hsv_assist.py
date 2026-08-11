from pathlib import Path

import cv2
import numpy as np

from yolo_jetson.zed_yolo_node import (
    HSVColorValidator,
    HSVConfig,
    clamp_bbox,
    format_detection,
)


def hsv_bgr(hue, saturation=255, value=255):
    pixel = np.uint8([[[hue, saturation, value]]])
    return tuple(int(channel) for channel in cv2.cvtColor(
        pixel, cv2.COLOR_HSV2BGR)[0, 0])


def colored_frame(color, bbox=(20, 20, 80, 80), shape=(100, 100, 3)):
    frame = np.full(shape, 255, dtype=np.uint8)
    x1, y1, x2, y2 = bbox
    cv2.rectangle(frame, (x1, y1), (x2 - 1, y2 - 1), color, -1)
    return frame


def validator(**overrides):
    return HSVColorValidator(HSVConfig(**overrides))


def test_red_low_and_high_hue_bands_match_but_green_does_not():
    subject = validator(morph_open_px=1, morph_close_px=1)
    bbox = (20, 20, 80, 80)
    assert subject.validate(
        colored_frame(hsv_bgr(0), bbox), 'red', bbox).matched
    assert subject.validate(
        colored_frame(hsv_bgr(175), bbox), 'red', bbox).matched
    assert not subject.validate(
        colored_frame(hsv_bgr(60), bbox), 'red', bbox).matched


def test_green_matches_and_low_saturation_gray_does_not():
    subject = validator(morph_open_px=1, morph_close_px=1)
    bbox = (20, 20, 80, 80)
    assert subject.validate(
        colored_frame(hsv_bgr(60), bbox), 'green', bbox).matched
    gray = colored_frame(hsv_bgr(60, saturation=10, value=120), bbox)
    assert not subject.validate(gray, 'green', bbox).matched


def test_black_compact_shape_matches_full_dark_shadow_and_noise_do_not():
    subject = validator(morph_open_px=3, morph_close_px=3)
    bbox = (10, 10, 90, 90)
    compact = np.full((100, 100, 3), 255, dtype=np.uint8)
    cv2.circle(compact, (50, 50), 25, (10, 10, 10), -1)
    result = subject.validate(compact, 'black', bbox)
    assert result.matched
    assert result.solidity >= subject.config.min_solidity

    shadow = np.full((100, 100, 3), 255, dtype=np.uint8)
    shadow[10:90, 10:90] = 10
    assert not subject.validate(shadow, 'black', bbox).matched

    noise = np.full((100, 100, 3), 255, dtype=np.uint8)
    noise[45:50, 45:50] = 0
    assert not subject.validate(noise, 'black', bbox).matched


def test_bbox_clamps_and_small_or_empty_bbox_fails_closed():
    subject = validator(min_bbox_area_px=64)
    frame = colored_frame(hsv_bgr(0), (0, 0, 30, 30))
    assert clamp_bbox((-20, -20, 30, 30), frame.shape, 64) == (0, 0, 30, 30)
    assert subject.validate(frame, 'red', (-20, -20, 30, 30)).valid
    assert not subject.validate(frame, 'red', (5, 5, 5, 20)).valid
    assert not subject.validate(frame, 'red', (5, 5, 10, 10)).valid


def test_legacy_detection_text_contract_is_unchanged():
    assert format_detection('red', 0.876, (1.2, 2.8, 31.9, 42.1)) == (
        'class=red, conf=0.88, bbox=(1,2,31,42), center=(16,22)')


def test_topics_source_stamp_no_detection_and_safety_contract_remain():
    source = Path(__file__).parents[1] / 'yolo_jetson' / 'zed_yolo_node.py'
    text = source.read_text(encoding='utf-8')
    assert "'/yolo/detections'" in text
    assert "'/yolo/detection_stamp'" in text
    assert "'/yolo/annotated_image'" in text
    assert "detection_msg.data = 'no_detection'" in text
    assert 'source_header.stamp = msg.header.stamp' in text
    assert text.index('self.detection_stamp_pub.publish(source_header)') < \
        text.index('self.detection_pub.publish(detection_msg)')
    forbidden = (
        '/mavros/', 'set_position_target_local_ned_send',
        'MAV_CMD_DO_SET_MODE', 'MAV_CMD_COMPONENT_ARM_DISARM',
        'pyzed.sl.Camera',
    )
    assert not any(item in text for item in forbidden)
    assert 'model.predict' not in text
    assert 'from ultralytics' not in text
