import ast
import inspect
import math
from pathlib import Path

import numpy as np

from mission_control.parkur3_guidance_node import (
    Detection,
    DetectionStampMatcher,
    FreshnessGrace,
    Parkur3GuidanceNode,
    canonical_class,
    confirmation_count_for_color,
    estimate_bbox_depth,
    filter_yaw,
    gated_debug_command,
    proposed_debug_command,
    select_target_detection,
    TargetConfirmationTracker,
    target_side_from_center,
    confirmed_dry_run_command,
    depth_consistency,
    evaluate_diagnostic_simulation_gate,
    evaluate_real_motion_readiness,
    effective_visual_lock,
    hsv_heartbeat_is_fresh,
    select_conflicting_color_detection,
    SimulatedP3StateMachine,
    yaw_error_from_camera,
)
from mission_control.kamikaze_node import KamikazeNode


class StampHeader:
    def __init__(self, stamp_ns):
        self.stamp_ns = stamp_ns
        self.frame_id = 'zed_camera'


def matcher_payload(confidence=0.8):
    return (
        f'class=red buoy, conf={confidence}, '
        'bbox=(665,510,735,720)')


def test_detection_before_stamp_waits_then_matches_once():
    matcher = DetectionStampMatcher(timeout_s=0.25)
    assert matcher.add_detection(matcher_payload(), 10.0) is None
    assert matcher.last_consumed_stamp_ns == 0
    pair = matcher.add_stamp(100, StampHeader(100), 10.1)
    assert pair.payload == matcher_payload()
    assert pair.stamp_ns == 100
    assert matcher._match(10.1) is None


def test_stamp_before_detection_matches_once():
    matcher = DetectionStampMatcher(timeout_s=0.25)
    assert matcher.add_stamp(100, StampHeader(100), 10.0) is None
    pair = matcher.add_detection(matcher_payload(), 10.1)
    assert pair.stamp_ns == 100
    assert matcher._match(10.1) is None


def test_duplicate_stamp_and_detection_do_not_create_second_pair():
    matcher = DetectionStampMatcher(timeout_s=0.25)
    subject = tracker()
    first = matcher.add_detection(matcher_payload(), 10.0)
    assert first is None
    pair = matcher.add_stamp(100, StampHeader(100), 10.01)
    assert pair is not None
    status = subject.observe(det(), 4.0, 10.0, depth_stamp_s=20.0)
    assert status.count == 1
    assert matcher.add_detection(matcher_payload(), 10.02) is None
    assert matcher.add_stamp(100, StampHeader(100), 10.03) is None
    assert matcher.last_consumed_stamp_ns == 100
    assert matcher.add_stamp(200, StampHeader(200), 10.04) is None
    assert matcher.last_consumed_stamp_ns == 100
    assert subject.status(10.04).count == 1


def test_unmatched_detection_expires_silently():
    matcher = DetectionStampMatcher(timeout_s=0.25)
    matcher.add_detection(matcher_payload(), 10.0)
    matcher.expire(10.26)
    assert not matcher.pending_detections
    assert matcher.last_consumed_stamp_ns == 0


def test_matched_no_detection_is_delivered_as_real_frame():
    matcher = DetectionStampMatcher(timeout_s=0.25)
    subject = tracker()
    observe_series(subject, [4.0, 4.0, 4.0])
    matcher.add_detection('no_detection', 10.0)
    pair = matcher.add_stamp(100, StampHeader(100), 10.1)
    assert pair.payload == 'no_detection'
    status = subject.miss(10.7, 'no_matching_detection')
    assert status.miss_count == 1
    assert status.state == 'TARGET_TEMPORARILY_LOST'


def test_hsv_heartbeat_is_fresh_without_target_payload():
    assert hsv_heartbeat_is_fresh(
        receipt_age_s=0.10, frame_age_s=0.12, timeout_s=1.5,
        detection_fresh=False)


def test_normal_8_to_10_hz_heartbeat_and_bounded_jitter_stay_fresh():
    for age_s in (0.10, 0.125, 0.25, 0.75, 1.49):
        assert hsv_heartbeat_is_fresh(
            age_s, age_s, timeout_s=1.5, detection_fresh=False)
    guard = FreshnessGrace(1.5)
    assert guard.update(True, 10.0) == (True, 0.0)
    tolerated, elapsed = guard.update(False, 10.1)
    assert tolerated and elapsed == 0.0
    tolerated, elapsed = guard.update(False, 11.4)
    assert tolerated and math.isclose(elapsed, 1.3)


def test_transient_hsv_stale_recovers_but_prolonged_loss_fails_closed():
    guard = FreshnessGrace(1.5)
    assert guard.update(False, 19.0) == (False, 0.0)
    guard.update(True, 20.0)
    assert guard.update(False, 21.6)[0]
    assert guard.update(True, 22.0) == (True, 0.0)
    assert guard.stale_since_s is None
    assert guard.update(False, 23.6)[0]
    tolerated, elapsed = guard.update(False, 25.2)
    assert not tolerated
    assert math.isclose(elapsed, 1.6)


def test_fresh_detection_pair_cannot_report_contradictory_hsv_stale():
    assert hsv_heartbeat_is_fresh(
        receipt_age_s=math.inf, frame_age_s=math.inf, timeout_s=1.5,
        detection_fresh=True)


def test_hsv_freshness_uses_ros_clock_callbacks_not_monotonic_clock():
    source = Path(inspect.getsourcefile(Parkur3GuidanceNode)).read_text(
        encoding='utf-8')
    callback = source[source.index('    def on_detection_stamp'):
                      source.index('    def on_detections')]
    publish = source[source.index('    def publish_debug'):]
    assert 'self.get_clock().now()' in callback
    assert 'time.monotonic' not in callback
    assert 'hsv_heartbeat_age = self._age' in publish
    assert 'hsv_last_frame_age = self._source_age' in publish


def test_callback_order_produces_identical_three_frame_confirmation():
    def confirm(order):
        matcher = DetectionStampMatcher(timeout_s=0.25)
        subject = tracker()
        status = None
        for index in range(3):
            stamp_ns = (index + 1) * 100
            header = StampHeader(stamp_ns)
            if order == 'detection_first':
                matcher.add_detection(matcher_payload(), 10.0 + index * 0.3)
                pair = matcher.add_stamp(
                    stamp_ns, header, 10.01 + index * 0.3)
            else:
                matcher.add_stamp(stamp_ns, header, 10.0 + index * 0.3)
                pair = matcher.add_detection(
                    matcher_payload(), 10.01 + index * 0.3)
            status = subject.observe(
                det(), 4.0, 10.0 + index * 0.3,
                depth_stamp_s=20.0 + index * 0.3)
            assert pair is not None
        return status

    for order in ('detection_first', 'stamp_first'):
        status = confirm(order)
        assert status.count == 3
        assert status.confirmed


def test_guidance_search_parameters_are_declared_before_access():
    source_path = Path(inspect.getsourcefile(Parkur3GuidanceNode))
    tree = ast.parse(source_path.read_text(encoding='utf-8'))
    guidance_class = next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.ClassDef)
        and node.name == 'Parkur3GuidanceNode'
    )
    init_method = next(
        node for node in guidance_class.body
        if isinstance(node, ast.FunctionDef) and node.name == '__init__')
    defaults_assignment = next(
        node for node in init_method.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == 'defaults'
                for target in node.targets))
    defaults = {
        key.value: value.value
        for key, value in zip(
            defaults_assignment.value.keys, defaults_assignment.value.values)
    }
    expected = {
        'search_step_deg': 5.0,
        'search_limit_deg': 15.0,
        'search_settle_s': 1.3,
        'contact_confirm_duration_s': 0.8,
    }
    assert {name: defaults[name] for name in expected} == expected

    accessed_parameters = {
        call.args[0].value
        for call in ast.walk(init_method)
        if isinstance(call, ast.Call)
        and isinstance(call.func, ast.Attribute)
        and call.func.attr == '_param'
        and call.args
        and isinstance(call.args[0], ast.Constant)
    }
    assert expected.keys() <= accessed_parameters
    assert accessed_parameters <= defaults.keys()


def det(cx=50, cy=50, width=40, height=40, confidence=0.8,
        class_name='red buoy'):
    return Detection(
        class_name=class_name, confidence=confidence,
        x1=cx - width / 2, y1=cy - height / 2,
        x2=cx + width / 2, y2=cy + height / 2)


def estimate(image, encoding='32FC1', detection=None, ratio=0.25):
    return estimate_bbox_depth(
        image, encoding, detection or det(), 100, 100,
        0.3, 20.0, ratio, roi_mode='center')


def test_depth_32fc1_is_metres_and_uses_median():
    image = np.full((100, 100), 4.0, dtype=np.float32)
    image[50, 50] = 18.0
    result = estimate(image)
    assert result.valid
    assert math.isclose(result.distance_m, 4.0)


def test_depth_16uc1_openni_millimetres_to_metres():
    image = np.full((100, 100), 2500, dtype=np.uint16)
    result = estimate(image, '16UC1')
    assert result.valid
    assert math.isclose(result.distance_m, 2.5)


def test_depth_rejects_nan_inf_zero_and_reports_ratio():
    image = np.zeros((100, 100), dtype=np.float32)
    # Merkez ROI 20x20; yarisi gecerli, digerleri gecersiz.
    image[40:50, 40:60] = 3.0
    image[50:55, 40:60] = np.nan
    image[55:60, 40:60] = np.inf
    result = estimate(image, ratio=0.40)
    assert result.valid
    assert math.isclose(result.valid_ratio, 0.5)
    assert math.isclose(result.distance_m, 3.0)


def test_depth_invalid_when_valid_pixel_ratio_too_low():
    image = np.zeros((100, 100), dtype=np.float32)
    image[40:44, 40:60] = 3.0
    result = estimate(image, ratio=0.25)
    assert not result.valid
    assert result.valid_ratio < 0.25


def test_bbox_is_clamped_to_depth_image():
    image = np.full((50, 50), 6.0, dtype=np.float32)
    outside = Detection('red buoy', 0.9, -30, -20, 30, 30)
    result = estimate_bbox_depth(
        image, '32FC1', outside, 100, 100, 0.3, 20.0, 0.25,
        roi_mode='center')
    assert result.valid
    assert math.isclose(result.distance_m, 6.0)


def test_upper_eroded_depth_roi_avoids_water_contact_bottom():
    image = np.full((100, 100), 9.0, dtype=np.float32)
    target = det(cx=50, cy=50, width=40, height=60)
    # Bbox y=20..80; yeni ROI y=35..56 ve x=38..62.
    image[35:56, 38:62] = 4.0
    image[56:81, 30:71] = 1.0  # su/kenar kontaminasyonu
    result = estimate_bbox_depth(
        image, '32FC1', target, 100, 100, 0.3, 20.0, 0.25,
        roi_mode='upper_eroded', bbox_inset_fraction=0.20,
        roi_vertical_start=0.25, roi_vertical_end=0.60)
    assert result.valid
    assert math.isclose(result.distance_m, 4.0)


def test_canonical_class_accepts_supported_spellings_only():
    assert canonical_class('red') == 'red'
    assert canonical_class(' RED BUOY ') == 'red'
    assert canonical_class('green buoy') == 'green'
    assert canonical_class('BLACK BUOY') == 'black'
    assert canonical_class('orange buoy') == 'orange buoy'
    assert canonical_class('yellow buoy') == 'yellow buoy'


def test_stateless_target_selection_filters_color_and_uses_highest_confidence():
    detections = [
        Detection('black buoy', 0.99, 1, 1, 10, 10),
        Detection('green buoy', 0.98, 1, 1, 10, 10),
        Detection('orange buoy', 0.97, 1, 1, 10, 10),
        Detection('yellow buoy', 0.96, 1, 1, 10, 10),
        Detection('red buoy', 0.20, 1, 1, 10, 10),
        Detection('RED', 0.75, 20, 20, 30, 30),
    ]
    selected = select_target_detection(detections, 'red', 0.20)
    assert selected.class_name == 'RED'
    assert selected.confidence == 0.75
    assert select_target_detection(detections, 'green', 0.20).confidence == 0.98
    assert select_target_detection(detections, 'black', 0.20).confidence == 0.99


def test_target_confidence_boundary_and_unknown():
    assert select_target_detection(
        [Detection('red buoy', 0.20, 1, 1, 10, 10)], 'red', 0.20)
    assert select_target_detection(
        [Detection('red buoy', 0.199, 1, 1, 10, 10)], 'red', 0.20) is None
    assert select_target_detection(
        [Detection('red buoy', 0.99, 1, 1, 10, 10)], 'unknown', 0.20) is None


def test_guidance_has_no_forbidden_motion_publishers():
    source = inspect.getsource(Parkur3GuidanceNode)
    for topic in (
        '/mavros/set_mode',
        '/mavros/setpoint_raw/local',
        '/mavros/setpoint_raw/global',
        '/mavros/setpoint_velocity/cmd_vel',
        '/mavros/setpoint_velocity/cmd_vel_unstamped',
        '/mavros/setpoint_position/global',
        '/mavros/rc/override',
    ):
        assert topic not in source


def test_yaw_ema_preserves_sign_and_filters():
    assert filter_yaw(None, -10.0, 0.5) == -10.0
    assert filter_yaw(None, 10.0, 0.5) == 10.0
    assert filter_yaw(0.0, 10.0, 0.25) == 2.5
    assert filter_yaw(5.0, 0.0, 1.0) == 0.0


def test_camera_yaw_sign_left_right_and_center():
    assert yaw_error_from_camera(400, 640, 500) < 0.0
    assert yaw_error_from_camera(880, 640, 500) > 0.0
    assert yaw_error_from_camera(640, 640, 500) == 0.0


def test_gated_proposal_is_zero_without_target_or_depth():
    args = (4.0, 10.0, 1.5, 4.0, 0.5, 0.4, 0.02)
    assert gated_debug_command(True, False, True, *args) == (
        0.0, 0.0, 'TARGET_LOST')
    assert gated_debug_command(True, True, False, *args) == (
        0.0, 0.0, 'DEPTH_INVALID')
    assert gated_debug_command(False, True, True, *args) == (
        0.0, 0.0, 'INHIBITED')


def test_proposed_command_stops_close_target():
    linear, yaw, state = proposed_debug_command(
        1.0, 10.0, 1.5, 4.0, 0.5, 0.4, 0.02)
    assert (linear, yaw) == (0.0, 0.0)
    assert state == 'TARGET_REACHED_CANDIDATE'


def test_proposed_command_far_target_is_positive_and_limited():
    linear, yaw, state = proposed_debug_command(
        8.0, 5.0, 1.5, 4.0, 0.5, 0.4, 0.02)
    assert 0.0 < linear <= 0.5
    assert abs(yaw) <= 0.4
    assert state == 'TRACKING_DEBUG'


def test_proposed_command_reduces_speed_for_large_yaw_and_clamps_rate():
    straight, _, _ = proposed_debug_command(
        8.0, 0.0, 1.5, 4.0, 0.5, 0.4, 0.02)
    turning, yaw, _ = proposed_debug_command(
        8.0, 40.0, 1.5, 4.0, 0.5, 0.4, 0.02)
    assert turning < straight
    assert yaw == -0.4


def tracker(**overrides):
    params = dict(
        required_count=3, window_s=2.0, max_gap_s=0.8,
        reacquire_grace_s=1.0, min_iou=0.10,
        max_center_delta=0.35, max_size_ratio=2.5,
        max_depth_spread_m=0.6, max_depth_spread_ratio=0.2)
    params.update(overrides)
    return TargetConfirmationTracker(**params)


def observe_series(subject, distances, centers=None, start=10.0, step=0.3):
    centers = centers or [(50, 50)] * len(distances)
    status = None
    for index, (distance, center) in enumerate(zip(distances, centers)):
        status = subject.observe(
            det(cx=center[0], cy=center[1]), distance,
            start + index * step)
    return status


def dry_command(state, target=True, depth=True, consistent=True,
                distance=4.0, yaw=0.0, inputs=True):
    return confirmed_dry_run_command(
        inputs, state, target, depth, consistent, distance, yaw,
        8.0, 1.0, 2.0, 4.0, 0.5, 0.15, 0.4, 0.02)


def test_one_detection_is_candidate_and_motion_is_zero():
    status = tracker().observe(det(), 4.0, 10.0)
    assert status.state == 'TARGET_CANDIDATE_1'
    assert not status.confirmed
    assert dry_command(status.state)[:2] == (0.0, 0.0)


def test_two_detections_are_still_unconfirmed_and_stopped():
    status = observe_series(tracker(), [4.0, 4.1])
    assert status.state == 'TARGET_CANDIDATE_2'
    assert not status.confirmed
    assert dry_command(status.state)[:2] == (0.0, 0.0)


def test_three_matching_detections_and_depths_confirm_target():
    status = observe_series(tracker(), [4.0, 4.1, 3.9])
    assert status.state == 'TARGET_CONFIRMED'
    assert status.confirmed and status.depth_consistent
    assert math.isclose(status.depth_median_m, 4.0)


def test_guidance_confirmation_count_is_color_specific():
    assert confirmation_count_for_color('red', 3, 4) == 3
    assert confirmation_count_for_color('red buoy', 3, 4) == 3
    assert confirmation_count_for_color('green', 3, 4) == 3
    assert confirmation_count_for_color('green buoy', 3, 4) == 3
    assert confirmation_count_for_color('black', 3, 4) == 4
    assert confirmation_count_for_color('black buoy', 3, 4) == 4


def test_guidance_target_side_contract_for_left_center_and_right():
    assert target_side_from_center(500, 640, 40) == 'left'
    assert target_side_from_center(620, 640, 40) == 'center'
    assert target_side_from_center(780, 640, 40) == 'right'


def test_guidance_black_requires_four_valid_detection_depth_samples():
    subject = tracker(required_count=4)
    for index in range(3):
        status = subject.observe(
            det(class_name='black'), 4.0, 10.0 + index * 0.3,
            depth_stamp_s=20.0 + index * 0.3)
        assert status.count == index + 1
        assert not status.confirmed
    status = subject.observe(
        det(class_name='black'), 4.0, 10.9, depth_stamp_s=20.9)
    assert status.count == 4
    assert status.confirmed


def test_guidance_red_and_green_confirm_with_three_valid_samples():
    for class_name in ('red', 'green'):
        subject = tracker(required_count=confirmation_count_for_color(
            class_name, 3, 4))
        status = None
        for index in range(3):
            status = subject.observe(
                det(class_name=class_name), 4.0, 30.0 + index * 0.3,
                depth_stamp_s=40.0 + index * 0.3)
        assert status.count == 3
        assert status.confirmed


def test_changing_guidance_threshold_clears_prior_confirmation_history():
    subject = tracker(required_count=3)
    assert observe_series(subject, [4.0, 4.0, 4.0]).confirmed
    subject.set_required_count(4, 'black_selected')
    status = subject.status(11.0)
    assert subject.required_count == 4
    assert status.count == 0
    assert not status.confirmed
    assert status.loss_reason == 'black_selected'


def test_confirmed_fixed_target_stays_confirmed_for_ten_seconds():
    subject = tracker()
    status = None
    for index in range(34):
        stamp_s = 10.0 + index * 0.3
        status = subject.observe(
            det(), 4.0 + (index % 3 - 1) * 0.02, stamp_s,
            depth_stamp_s=20.0 + index * 0.3)
        if index >= 2:
            assert status.count == 3
            assert status.confirmed
    assert status.state == 'TARGET_CONFIRMED'


def test_confirmed_target_does_not_reset_when_window_age_expires():
    subject = tracker(window_s=2.0, max_gap_s=0.8)
    observe_series(subject, [4.0, 4.0, 4.0])
    status = None
    for stamp_s in (10.9, 11.2, 11.5, 11.8, 12.1):
        status = subject.observe(
            det(), 4.0, stamp_s, depth_stamp_s=stamp_s + 10.0)
    assert status.count == 3
    assert status.confirmed


def test_confirmed_target_is_not_forced_through_acquisition_after_fresh_gap():
    subject = tracker(max_gap_s=0.8)
    observe_series(subject, [4.0, 4.0, 4.0])
    status = subject.observe(
        det(), 4.0, 11.5, depth_stamp_s=21.5)
    assert status.count == 3
    assert status.confirmed


def test_confirmed_visual_lock_survives_inconsistent_depth_but_marks_it_unsafe():
    subject = tracker()
    observe_series(subject, [4.0, 4.0, 4.0])
    status = subject.observe(
        det(), 8.0, 10.9, depth_stamp_s=20.9)
    assert status.count == 3
    assert status.confirmed
    assert not status.depth_consistent
    assert status.loss_reason == 'depth_inconsistent'


def test_same_depth_frame_cannot_count_as_three_measurements():
    subject = tracker()
    subject.observe(det(), 4.0, 10.0, depth_stamp_s=9.95)
    status = subject.observe(det(), 4.0, 10.3, depth_stamp_s=9.95)
    assert status.count == 1
    assert status.miss_count == 1
    assert not status.confirmed


def test_inconsistent_three_depths_wait_for_fourth_measurement():
    subject = tracker()
    status = observe_series(subject, [4.0, 4.1, 7.0])
    assert not status.confirmed
    assert status.state == 'TARGET_CANDIDATE_2'
    assert status.loss_reason == 'depth_inconsistent'
    status = subject.observe(det(), 4.05, 10.9)
    assert status.confirmed


def test_far_bbox_is_not_accepted_as_same_physical_target():
    subject = tracker()
    subject.observe(det(cx=20, cy=50), 4.0, 10.0)
    status = subject.observe(det(cx=85, cy=50), 4.0, 10.3)
    assert status.count == 1
    assert not status.confirmed
    assert status.loss_reason == 'candidate_geometry_changed'


def test_small_bbox_motion_preserves_confirmation_history():
    subject = tracker()
    status = observe_series(
        subject, [4.0, 4.05, 3.95],
        centers=[(50, 50), (54, 51), (58, 52)])
    assert status.confirmed
    assert status.count == 3


def test_confirmed_green_lock_tracks_smooth_motion_from_x850_to_x650():
    subject = tracker()
    for index, center_x in enumerate((850, 845, 840)):
        status = subject.observe(
            det(cx=center_x, cy=360, width=120, height=180,
                class_name='green'),
            1.65, 10.0 + index * 0.2, 20.0 + index * 0.2)
    assert status.confirmed
    for index, center_x in enumerate(range(820, 649, -20), start=3):
        status = subject.observe(
            det(cx=center_x, cy=360, width=120, height=180,
                class_name='green'),
            1.65 - index * 0.01,
            10.0 + index * 0.2, 20.0 + index * 0.2)
        assert status.confirmed
        assert status.state == 'TARGET_CONFIRMED'


def test_confirmed_lock_allows_large_approach_scale_change_with_continuity():
    subject = tracker()
    for index in range(3):
        status = subject.observe(
            det(cx=650, cy=360, width=80, height=120,
                class_name='green'),
            2.0, 10.0 + index * 0.2, 20.0 + index * 0.2)
    assert status.confirmed
    # Area grows by > max_size_ratio while center continuity stays strong.
    status = subject.observe(
        det(cx=655, cy=365, width=160, height=240,
            class_name='green'),
        1.6, 10.6, 20.6)
    assert status.confirmed
    assert status.center_delta <= subject.max_center_delta


def test_brief_depth_invalid_frames_preserve_visual_lock():
    subject = tracker()
    observe_series(subject, [1.6, 1.6, 1.6])
    for stamp_s in (10.7, 10.9, 11.1):
        status = subject.maintain_visual(det(), stamp_s)
        assert status.confirmed
    assert dry_command(
        status.state, target=True, depth=False,
        consistent=status.depth_consistent)[:2] == (0.0, 0.0)


def test_wrong_color_cannot_maintain_confirmed_green_lock():
    subject = tracker(reacquire_grace_s=0.5)
    for index in range(3):
        subject.observe(
            det(class_name='green'), 1.6,
            10.0 + index * 0.2, 20.0 + index * 0.2)
    temporary = subject.maintain_visual(
        det(class_name='red'), 10.7)
    assert not temporary.confirmed
    assert not effective_visual_lock(temporary)
    assert temporary.loss_reason == 'wrong_class'


def test_fresh_red_evidence_conflicts_with_requested_green():
    detections = [det(class_name='red', confidence=0.74)]
    conflict = select_conflicting_color_detection(
        detections, 'green', 0.20)
    assert canonical_class(conflict.class_name) == 'red'
    assert select_target_detection(detections, 'green', 0.20) is None


def test_single_miss_is_temporary_loss_and_stops_proposal():
    subject = tracker()
    observe_series(subject, [4.0, 4.0, 4.0])
    status = subject.miss(10.7, 'no_detection')
    assert status.state == 'TARGET_TEMPORARILY_LOST'
    assert status.confirmed
    assert dry_command(status.state, target=False)[:2] == (0.0, 0.0)


def test_long_loss_clears_history_and_becomes_target_lost():
    subject = tracker()
    observe_series(subject, [4.0, 4.0, 4.0])
    subject.miss(10.7, 'no_detection')
    status = subject.status(12.0)
    assert status.state == 'TARGET_LOST'
    assert status.count == 0
    assert not status.confirmed


def test_stale_or_inconsistent_depth_disables_approach():
    assert dry_command('TARGET_CONFIRMED', depth=False)[0:2] == (0.0, 0.0)
    assert dry_command('TARGET_CONFIRMED', consistent=False)[0:2] == (0.0, 0.0)


def test_large_yaw_allows_only_diagnostic_alignment():
    linear, yaw, state = dry_command('TARGET_CONFIRMED', yaw=20.0)
    assert linear == 0.0
    assert yaw != 0.0
    assert state == 'ALIGN'


def test_close_target_uses_limited_final_approach_speed():
    linear, _yaw, state = dry_command(
        'TARGET_CONFIRMED', distance=1.5, yaw=2.0)
    assert 0.0 < linear <= 0.15
    assert state == 'FINAL_APPROACH'


def test_contact_threshold_stops_without_waiting_for_zero_depth():
    linear, yaw, state = dry_command(
        'TARGET_CONFIRMED', distance=1.0, yaw=0.0)
    assert (linear, yaw) == (0.0, 0.0)
    assert state == 'CONTACT_CANDIDATE'


def test_depth_consistency_checks_absolute_and_relative_spread():
    ok, median, spread, ratio = depth_consistency([4.0, 4.1, 3.9], 0.6, 0.2)
    assert ok and math.isclose(median, 4.0)
    assert math.isclose(spread, 0.2)
    assert ratio <= 0.2
    assert not depth_consistency([1.0, 1.1, 1.5], 0.6, 0.2)[0]


def test_dry_run_and_send_velocity_safety_invariants():
    guidance_source = inspect.getsource(Parkur3GuidanceNode)
    kamikaze_source = inspect.getsource(KamikazeNode.setpoint_loop)
    assert 'status.command_allowed = False' in guidance_source
    assert 'not self.send_velocity' in kamikaze_source
    yaml_path = Path(__file__).parents[1] / 'config' / 'mission_params.yaml'
    yaml_text = yaml_path.read_text(encoding='utf-8')
    assert 'send_velocity: false' in yaml_text
    assert 'enable_motion: false' in yaml_text
    assert 'enable_setpoint_publish: false' in yaml_text
    assert 'target_confirm_count: 3' in yaml_text
    assert 'target_black_confirm_count: 4' in yaml_text


def sim_machine():
    return SimulatedP3StateMachine(
        search_step_deg=5.0, search_limit_deg=15.0,
        search_settle_s=1.3, contact_confirm_duration_s=0.8,
        max_yaw_rate=0.4, yaw_gain=0.02)


def simulation_gate(**overrides):
    values = dict(
        requested=True, debug_only=True, command_allowed=False,
        enable_motion=False, enable_setpoint_publish=False,
        send_velocity=False, armed=False, operator_override=False,
        emergency=False)
    values.update(overrides)
    return evaluate_diagnostic_simulation_gate(**values)


def test_simulation_gate_defaults_to_disabled_and_waiting():
    allowed, reason = simulation_gate(requested=False)
    assert not allowed and reason == 'disabled'
    out = sim_update(sim_machine(), p3=allowed)
    assert out.state == 'P3_WAITING'
    assert (out.proposed_linear, out.proposed_yaw) == (0.0, 0.0)


def test_safe_simulation_gate_can_progress_while_mission_is_ready():
    allowed, reason = simulation_gate()
    assert allowed and reason == 'enabled_safe_dry_run'
    subject = sim_machine()
    precheck = sim_update(subject, p3=allowed, precheck=False)
    assert precheck.state == 'P3_PRECHECK'
    ready = sim_update(subject, now=10.1, p3=allowed, precheck=True)
    assert ready.state == 'P3_GUIDED_READY_SIM'


def test_simulation_gate_rejects_armed_or_non_debug_operation():
    assert simulation_gate(armed=True) == (False, 'rejected_armed')
    assert simulation_gate(debug_only=False) == (
        False, 'rejected_not_debug')


def test_simulation_gate_rejects_every_open_motion_gate():
    for gate in (
            'command_allowed', 'enable_motion',
            'enable_setpoint_publish', 'send_velocity'):
        allowed, reason = simulation_gate(**{gate: True})
        assert not allowed
        assert reason == 'rejected_motion_gate_open'


def test_rejected_override_or_emergency_aborts_and_stops():
    for gate, reason in (
            ('operator_override', 'rejected_override'),
            ('emergency', 'rejected_emergency')):
        allowed, activation_reason = simulation_gate(**{gate: True})
        assert not allowed and activation_reason == reason
        out = sim_update(
            sim_machine(), p3=True,
            override=gate == 'operator_override',
            emergency=gate == 'emergency')
        assert out.state == 'P3_ABORTED'
        assert (out.proposed_linear, out.proposed_yaw) == (0.0, 0.0)
        assert not out.would_publish_motion


def sim_update(subject, now=10.0, p3=True, precheck=True,
               confirmation='TARGET_LOST', target=False, confirmed=False,
               depth=False, yaw=0.0, distance=4.0, emergency=False,
               override=False, connected=True, linear=0.3, yaw_rate=0.1):
    return subject.update(
        now_s=now, p3_active=p3, precheck_ok=precheck,
        precheck_reason='' if precheck else 'camera_info_stale',
        confirmation_state=confirmation, target_present=target,
        target_confirmed=confirmed, depth_fresh_consistent=depth,
        yaw_error_deg=yaw, distance_m=distance,
        align_threshold_deg=8.0, final_distance_m=2.0,
        contact_distance_m=1.0, base_linear=linear,
        base_yaw=yaw_rate, emergency=emergency,
        operator_override=override, mavros_connected=connected)


def advance_to_guided_ready(subject, now=10.0):
    return sim_update(subject, now=now)


def test_sim_precheck_missing_stays_stopped_and_does_not_request_guided():
    out = sim_update(sim_machine(), precheck=False)
    assert out.state == 'P3_PRECHECK'
    assert (out.proposed_linear, out.proposed_yaw) == (0.0, 0.0)
    assert not out.would_request_guided


def test_sim_precheck_complete_enters_guided_ready_without_sending_request():
    out = advance_to_guided_ready(sim_machine())
    assert out.state == 'P3_GUIDED_READY_SIM'
    assert out.would_request_guided
    # Sim output has no sent flag by design; ROS status hard-codes it false.
    source = inspect.getsource(Parkur3GuidanceNode)
    assert 'status.guided_request_sent = False' in source


def test_search_pattern_is_bounded_and_has_zero_linear_speed():
    subject = sim_machine()
    advance_to_guided_ready(subject, 10.0)
    offsets = []
    now = 10.1
    for _index in range(10):
        out = sim_update(subject, now=now)
        offsets.append(out.search_heading_offset_deg)
        assert out.proposed_linear == 0.0
        now += 1.31
    assert offsets == [0.0, 5.0, 0.0, -5.0, 10.0,
                       0.0, -10.0, 15.0, 0.0, -15.0]


def test_one_detection_maps_existing_tracker_to_target_confirming():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(
        subject, now=10.1, confirmation='TARGET_CANDIDATE_1',
        target=True, confirmed=False, depth=True)
    assert out.state == 'P3_TARGET_CONFIRMING'
    assert out.proposed_linear == 0.0


def test_confirmed_target_with_large_yaw_enters_align():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(
        subject, now=10.1, confirmation='TARGET_CONFIRMED',
        target=True, confirmed=True, depth=True, yaw=15.0)
    assert out.state == 'P3_ALIGN_SIM'
    assert out.proposed_linear == 0.0
    assert out.proposed_yaw != 0.0


def test_confirmed_aligned_target_enters_approach():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(
        subject, now=10.1, confirmation='TARGET_CONFIRMED',
        target=True, confirmed=True, depth=True, yaw=3.0, distance=4.0)
    assert out.state == 'P3_APPROACH_SIM'
    assert out.would_publish_motion


def test_final_approach_keeps_diagnostic_speed_limited():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(
        subject, now=10.1, confirmation='TARGET_CONFIRMED',
        target=True, confirmed=True, depth=True, yaw=2.0,
        distance=1.5, linear=0.15)
    assert out.state == 'P3_FINAL_APPROACH_SIM'
    assert 0.0 < out.proposed_linear <= 0.15


def test_contact_candidate_is_stopped_until_duration_elapses():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(
        subject, now=10.1, confirmation='TARGET_CONFIRMED',
        target=True, confirmed=True, depth=True, distance=1.0)
    assert out.state == 'P3_CONTACT_CANDIDATE'
    assert (out.proposed_linear, out.proposed_yaw) == (0.0, 0.0)
    assert not out.would_request_hold


def test_contact_duration_completes_only_in_sim_and_would_hold():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    kwargs = dict(
        confirmation='TARGET_CONFIRMED', target=True,
        confirmed=True, depth=True, distance=1.0)
    sim_update(subject, now=10.1, **kwargs)
    out = sim_update(subject, now=10.91, **kwargs)
    assert out.state == 'P3_COMPLETE_SIM'
    assert out.would_request_hold
    assert (out.proposed_linear, out.proposed_yaw) == (0.0, 0.0)
    source = inspect.getsource(Parkur3GuidanceNode)
    assert 'status.hold_request_sent = False' in source


def test_temporary_loss_stops_immediately():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(
        subject, now=10.1, confirmation='TARGET_TEMPORARILY_LOST')
    assert out.state == 'P3_TEMPORARILY_LOST'
    assert (out.proposed_linear, out.proposed_yaw) == (0.0, 0.0)


def test_reacquire_timeout_returns_to_search_sim():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    sim_update(subject, now=10.1, confirmation='TARGET_TEMPORARILY_LOST')
    out = sim_update(subject, now=11.2, confirmation='TARGET_LOST')
    assert out.state == 'P3_SEARCH_SIM'


def test_emergency_and_override_abort_with_zero_output():
    for keyword in ('emergency', 'override'):
        subject = sim_machine()
        advance_to_guided_ready(subject)
        out = sim_update(subject, now=10.1, **{keyword: True})
        assert out.state == 'P3_ABORTED'
        assert (out.proposed_linear, out.proposed_yaw) == (0.0, 0.0)
        assert out.abort_reason


def test_mavros_disconnect_aborts_after_precheck_progress():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(subject, now=10.1, connected=False)
    assert out.state == 'P3_ABORTED'
    assert out.abort_reason == 'mavros_disconnected'


def test_critical_sensor_stale_aborts_after_progress_and_latches():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    out = sim_update(subject, now=10.1, precheck=False)
    assert out.state == 'P3_ABORTED'
    assert out.abort_reason == 'camera_info_stale'
    recovered = sim_update(subject, now=10.2, precheck=True)
    assert recovered.state == 'P3_ABORTED'
    assert recovered.abort_reason == 'abort_latched_until_p3_exit'


def test_simulation_disable_clears_abort_and_all_transient_state():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    subject.search_step_index = 4
    subject.search_started_at = 9.0
    subject.contact_started_at = 9.5
    aborted = sim_update(subject, now=10.1, emergency=True)
    assert aborted.state == 'P3_ABORTED'

    disabled = sim_update(subject, now=10.2, p3=False)
    assert disabled.state == 'P3_WAITING'
    assert disabled.previous_state == 'P3_ABORTED'
    assert disabled.abort_reason == ''
    assert disabled.transition_reason == 'mission_state_not_parkur3'
    assert (disabled.proposed_linear, disabled.proposed_yaw) == (0.0, 0.0)
    assert not disabled.would_publish_motion
    assert subject.search_step_index == -1
    assert subject.search_started_at is None
    assert subject.contact_started_at is None
    source = inspect.getsource(Parkur3GuidanceNode.publish_debug)
    assert 'status.motion_message_published = False' in source


def test_simulation_reenable_starts_clean_after_abort_reset():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    sim_update(subject, now=10.1, emergency=True)
    sim_update(subject, now=10.2, p3=False)

    precheck = sim_update(subject, now=10.3, p3=True, precheck=False)
    assert precheck.state == 'P3_PRECHECK'
    assert precheck.abort_reason == ''
    ready = sim_update(subject, now=10.4, p3=True, precheck=True)
    assert ready.state == 'P3_GUIDED_READY_SIM'
    assert ready.abort_reason == ''


def test_abort_remains_latched_while_simulation_stays_active():
    subject = sim_machine()
    advance_to_guided_ready(subject)
    sim_update(subject, now=10.1, emergency=True)
    latched = sim_update(subject, now=10.2, p3=True)
    assert latched.state == 'P3_ABORTED'
    assert latched.abort_reason == 'abort_latched_until_p3_exit'
    assert (latched.proposed_linear, latched.proposed_yaw) == (0.0, 0.0)
    assert not latched.would_publish_motion


def readiness(**overrides):
    values = dict(
        mavros_connected=True, armed=True, actual_mode_guided=True,
        gps_fresh=True, ekf_healthy=True, heading_fresh=True,
        servo8_valid=True, target_confirmed=True,
        depth_fresh_consistent=True, operator_override=False,
        emergency=False, debug_only=False, command_allowed=True,
        enable_motion=True, enable_setpoint_publish=True)
    values.update(overrides)
    return evaluate_real_motion_readiness(**values)


def test_real_motion_readiness_requires_debug_and_authorization_gates():
    ready, reasons = readiness(
        debug_only=True, command_allowed=False, enable_motion=False,
        enable_setpoint_publish=False)
    assert not ready
    assert {'debug_only', 'command_not_allowed', 'motion_disabled',
            'setpoint_publish_disabled'} <= set(reasons)


def test_real_motion_readiness_requires_guided_and_armed():
    assert not readiness(actual_mode_guided=False)[0]
    assert 'not_guided' in readiness(actual_mode_guided=False)[1]
    assert not readiness(armed=False)[0]
    assert 'not_armed' in readiness(armed=False)[1]


def test_current_guidance_readiness_cannot_claim_unverified_navigation():
    source = inspect.getsource(Parkur3GuidanceNode.publish_debug)
    assert 'gps_fresh=False' in source
    assert 'ekf_healthy=False' in source
    assert 'heading_fresh=False' in source
    assert 'status.motion_message_published = False' in source
