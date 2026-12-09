import math

from mission_control.parkur3_fcu_feedback import ImpactMotionEvidenceTracker
from mission_control.parkur3_guidance_node import (
    ConfirmationStatus, effective_visual_lock)
from mission_control.parkur3_state_machine import Parkur3StateMachine as P3


def machine(**overrides):
    config = dict(
        target_lost_grace_s=0.35, align_enter_deg=5.0, align_exit_deg=8.0,
        align_hold_s=0.30, search_yaw_rate_deg_s=12.0,
        search_stages_deg=(5.0, 10.0, 10.0), search_timeout_s=25.0,
        reacquire_window_deg=10.0, reacquire_timeout_s=4.0,
        attack_yaw_hard_deg=15.0, terminal_speed_mps=0.11,
        terminal_depth_m=1.2, terminal_bbox_ratio=0.25,
        terminal_commit_min_s=1.5, terminal_commit_max_s=4.0,
        impact_depth_m=0.45, impact_bbox_ratio=0.55,
        impact_confirm_s=0.5, allow_visual_only_impact=False,
        yaw_gain=0.02, max_yaw_rate_deg_s=11.46,
        search_initial_half_angle_deg=5.0,
        search_second_half_angle_deg=10.0,
        search_max_half_angle_deg=10.0,
        search_advance_distance_m=0.0, search_advance_speed_mps=0.0,
        search_advance_timeout_s=20.0,
        search_widen_after_advances=3, search_max_advances=5,
        search_heading_tolerance_deg=1.5, search_heading_kp=0.8,
        search_yaw_rate_rps=0.10, search_settle_s=0.5,
        attack_yaw_kp=0.60, max_yaw_rate_rps=0.20,
        attack_error_fast_norm=0.08, attack_error_medium_norm=0.20,
        attack_error_slow_norm=0.35, attack_speed_fast_mps=0.20,
        attack_speed_medium_mps=0.15, attack_speed_slow_mps=0.08,
        depth_slow_distance_m=2.0, depth_near_speed_mps=0.11,
        depth_invalid_grace_s=0.35)
    config.update(overrides)
    return P3(**config)


def tick(subject, now, **overrides):
    values = dict(
        active=True, precheck_ok=True, target_detected=False,
        target_locked=False, yaw_error_deg=0.0, depth_m=-1.0,
        bbox_area_ratio=0.0, impact_motion_evidence=False,
        abort_reason='', precheck_failure_reason='', actual_heading_deg=359.0,
        local_xy=None, local_position_valid=False,
        pixel_error_x_norm=0.0, depth_valid=True)
    values.update(overrides)
    return subject.update(now, **values)


def settle(subject, start_s, heading_deg):
    first = tick(subject, start_s, actual_heading_deg=heading_deg)
    second = tick(subject, start_s + 0.6, actual_heading_deg=heading_deg)
    assert first.forward_mps == second.forward_mps == 0.0
    return second


def test_search_is_finite_yaw_only_five_then_ten_degree_sequence():
    subject = machine()
    tick(subject, 0.0, actual_heading_deg=359.0)
    assert subject.search_reference_heading_deg == 359.0
    expected = (
        (359.0, 'SEARCH_TO_POSITIVE_5'),
        (4.0, 'SEARCH_RETURN_CENTER_1'),
        (359.0, 'SEARCH_TO_NEGATIVE_5'),
        (354.0, 'SEARCH_RETURN_CENTER_2'),
        (359.0, 'SEARCH_TO_POSITIVE_10'),
        (9.0, 'SEARCH_RETURN_CENTER_3'),
        (359.0, 'SEARCH_TO_NEGATIVE_10'),
    )
    now = 0.1
    for heading, next_phase in expected:
        settle(subject, now, heading)
        assert subject.search_phase == next_phase
        now += 0.7
    before_abort = tick(subject, now, actual_heading_deg=349.0)
    assert before_abort.forward_mps == 0.0
    aborted = tick(subject, now + 0.6, actual_heading_deg=349.0)
    assert aborted.state == P3.ABORT
    assert aborted.abort_reason == 'search_sequence_exhausted'


def test_search_never_uses_local_or_global_position_and_never_advances():
    for source, xy in (
            ('LOCAL_POSITION', (100.0, 50.0)),
            ('GLOBAL_POSITION_INT', (40.0, 29.0)),
            ('NONE', None)):
        subject = machine()
        output = tick(
            subject, 0.0, actual_heading_deg=120.0,
            local_position_valid=xy is not None, local_xy=xy,
            position_source=source, horizontal_accuracy_m=0.1)
        assert output.state == P3.SEARCH
        assert output.forward_mps == 0.0
        assert output.search_advance_distance_m == 0.0
        assert output.search_advance_count == 0
        assert subject.search_phase != 'SEARCH_ADVANCE'


def test_search_timeout_aborts_stopped_without_position_dependency():
    subject = machine(search_timeout_s=1.0)
    tick(subject, 0.0, actual_heading_deg=90.0)
    aborted = tick(subject, 1.0, actual_heading_deg=90.0)
    assert aborted.state == P3.ABORT
    assert aborted.abort_reason == 'search_timeout'
    assert (aborted.forward_mps, aborted.yaw_rate_rps) == (0.0, 0.0)


def test_target_during_sweep_immediately_cancels_search():
    subject = machine()
    tick(subject, 0.0, actual_heading_deg=120.0)
    locked = tick(subject, 0.1, actual_heading_deg=118.0,
                  target_detected=True, target_locked=True)
    assert locked.state == P3.ALIGN
    assert locked.forward_mps == 0.0


def test_target_visible_with_missing_position_immediately_aligns():
    subject = machine()
    tick(subject, 0.0, actual_heading_deg=90.0,
         local_position_valid=False)
    acquired = tick(
        subject, 0.1, actual_heading_deg=90.0,
        local_position_valid=False, target_detected=True,
        target_locked=True)
    assert acquired.state == P3.ALIGN
    assert acquired.forward_mps == 0.0


def test_continuous_attack_pixel_error_speed_and_sign():
    subject = machine()
    subject.state = P3.ATTACK
    centered = tick(subject, 1.0, target_detected=True, target_locked=True,
                    depth_m=5.0, pixel_error_x_norm=0.0)
    assert centered.forward_mps == 0.20 and centered.yaw_rate_rps == 0.0
    medium = tick(subject, 1.1, target_detected=True, target_locked=True,
                  depth_m=5.0, pixel_error_x_norm=0.15)
    assert medium.forward_mps == 0.15 and medium.yaw_rate_rps < 0.0
    slow_left = tick(subject, 1.2, target_detected=True, target_locked=True,
                     depth_m=5.0, pixel_error_x_norm=-0.25)
    assert slow_left.forward_mps == 0.08 and slow_left.yaw_rate_rps > 0.0
    large = tick(subject, 1.3, target_detected=True, target_locked=True,
                 depth_m=5.0, pixel_error_x_norm=0.40)
    assert large.forward_mps == 0.0 and large.yaw_rate_rps < 0.0


def test_depth_near_reduces_speed_and_loss_reacquires():
    subject = machine()
    subject.state = P3.ATTACK
    near = tick(subject, 1.0, target_detected=True, target_locked=True,
                depth_m=1.8, pixel_error_x_norm=0.0)
    assert near.forward_mps == 0.11
    assert tick(subject, 1.1, depth_valid=False).forward_mps == 0.0
    assert tick(subject, 1.5, depth_valid=False).state == P3.REACQUIRE
    reacquired = tick(subject, 1.6, target_detected=True, target_locked=True)
    assert reacquired.state == P3.ALIGN


def test_attack_visual_disappearance_stops_immediately_then_reacquires():
    subject = machine(target_lost_grace_s=0.35)
    subject.state = P3.ATTACK
    moving = tick(
        subject, 1.0, target_detected=True, target_locked=True,
        depth_m=1.6, depth_valid=True, pixel_error_x_norm=0.0)
    assert moving.forward_mps == 0.11

    first_miss = tick(
        subject, 1.1, target_detected=False, target_locked=True,
        depth_m=-1.0, depth_valid=False)
    assert first_miss.state == P3.ATTACK
    assert first_miss.forward_mps == 0.0

    lost = tick(
        subject, 1.5, target_detected=False, target_locked=False,
        depth_m=-1.0, depth_valid=False)
    assert lost.state == P3.REACQUIRE
    assert lost.forward_mps == 0.0


def test_same_color_geometry_grace_never_permits_attack_forward():
    subject = machine(target_lost_grace_s=0.35)
    subject.state = P3.ATTACK
    status = ConfirmationStatus(
        confirmed=True, lock_maintenance_valid=False,
        depth_consistent=True, state='TARGET_TEMPORARILY_LOST')
    output = tick(
        subject, 1.0, target_detected=True,
        target_locked=effective_visual_lock(status), depth_m=1.6,
        depth_valid=(status.depth_consistent and
                     status.lock_maintenance_valid),
        pixel_error_x_norm=0.0)
    assert output.state == P3.ATTACK  # Existing loss grace remains.
    assert output.forward_mps == 0.0


def test_visual_near_evidence_alone_cannot_finish_but_motion_can():
    subject = machine()
    subject.state = P3.TERMINAL
    subject.terminal_since = 0.0
    subject.terminal_commit_budget_s = 4.0
    visual = tick(subject, 0.1, target_detected=True, target_locked=True,
                  depth_m=0.4, bbox_area_ratio=0.6)
    assert visual.state == P3.TERMINAL
    still = tick(subject, 0.8, target_detected=True, target_locked=True,
                 depth_m=0.4, bbox_area_ratio=0.6)
    assert still.state == P3.TERMINAL
    impact = tick(subject, 0.9, target_detected=True, target_locked=True,
                  depth_m=0.4, bbox_area_ratio=0.6,
                  impact_motion_evidence=True)
    assert impact.state == P3.IMPACT
    assert (impact.forward_mps, impact.yaw_rate_rps) == (0.0, 0.0)


def test_motion_evidence_requires_command_movement_drop_and_deceleration():
    tracker = ImpactMotionEvidenceTracker(confirm_samples=2)
    assert not tracker.update(0.0, 0.0, -2.0).detected
    assert not tracker.update(0.11, 0.10, 0.0).detected
    assert not tracker.update(0.11, 0.02, -0.8).detected
    confirmed = tracker.update(0.11, 0.02, -0.8)
    assert confirmed.detected
    assert confirmed.reason == 'velocity_drop_and_deceleration'
