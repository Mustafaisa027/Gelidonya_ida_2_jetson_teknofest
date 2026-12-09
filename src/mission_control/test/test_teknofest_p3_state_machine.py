import math

from mission_control.parkur3_state_machine import (
    DiagnosticP3Lifecycle, Parkur3StateMachine as P3)


def machine(**overrides):
    cfg = dict(
        target_lost_grace_s=0.35, align_enter_deg=5.0, align_exit_deg=8.0,
        align_hold_s=0.3, search_yaw_rate_deg_s=12.0,
        search_stages_deg=(5.0, 10.0, 10.0), search_timeout_s=25.0,
        reacquire_window_deg=10.0, reacquire_timeout_s=4.0,
        attack_speed_mps=0.2, attack_speed_medium_mps=0.15,
        attack_speed_large_error_mps=0.08, attack_yaw_soft_deg=5.0,
        attack_yaw_hard_deg=15.0, terminal_speed_mps=0.25,
        terminal_depth_m=1.2, terminal_bbox_ratio=0.25,
        terminal_commit_min_s=1.5, terminal_commit_max_s=4.0,
        impact_depth_m=0.45,
        impact_bbox_ratio=0.55, impact_confirm_s=0.5,
        allow_visual_only_impact=True, yaw_gain=1.0,
        max_yaw_rate_deg_s=25.0)
    cfg.update(overrides)
    return P3(**cfg)


def update(subject, now, **values):
    defaults = dict(active=True, precheck_ok=True, target_detected=False,
                    target_locked=False, yaw_error_deg=0.0, depth_m=-1.0,
                    bbox_area_ratio=0.0, impact_motion_evidence=False,
                    abort_reason='', precheck_failure_reason='',
                    actual_heading_deg=0.0, local_xy=None,
                    local_position_valid=False, pixel_error_x_norm=None,
                    depth_valid=True)
    defaults.update(values)
    return subject.update(now_s=now, **defaults)


def enter_attack(subject):
    assert update(subject, 0).state == P3.SEARCH
    assert update(subject, 0.1, target_detected=True,
                  target_locked=True).state == P3.ALIGN
    update(subject, 0.2, target_detected=True, target_locked=True)
    return update(subject, 0.6, target_detected=True, target_locked=True)


def test_precheck_search_align_attack_and_yaw_signs():
    subject = machine()
    assert update(subject, 0).state == P3.SEARCH
    left = update(subject, 0.1, target_detected=True, target_locked=True,
                  yaw_error_deg=-10.0)
    assert left.state == P3.ALIGN and left.yaw_rate_rps > 0.0
    right = update(subject, 0.2, target_detected=True, target_locked=True,
                   yaw_error_deg=10.0)
    assert right.yaw_rate_rps < 0.0
    update(subject, 0.3, target_detected=True, target_locked=True,
           yaw_error_deg=0.0)
    attack = update(subject, 0.7, target_detected=True, target_locked=True,
                    yaw_error_deg=0.0)
    assert attack.state == P3.ATTACK and attack.forward_mps == 0.2


def test_attack_speed_bands_and_dropout_grace():
    subject = machine()
    enter_attack(subject)
    assert update(subject, 0.7, target_detected=True,
                  target_locked=True, yaw_error_deg=7).forward_mps == 0.15
    assert update(subject, 0.8, target_detected=True,
                  target_locked=True, yaw_error_deg=20).forward_mps == 0.0
    assert update(subject, 0.9).state == P3.ATTACK
    assert update(subject, 1.3).state == P3.REACQUIRE


def test_reacquire_timeout_aborts_fail_closed():
    subject = machine(search_timeout_s=2.0, reacquire_timeout_s=0.5)
    enter_attack(subject)
    update(subject, 1.0)
    assert update(subject, 1.5).state == P3.REACQUIRE
    aborted = update(subject, 2.1)
    assert aborted.state == P3.ABORT
    assert aborted.abort_reason == 'reacquire_timeout'
    assert (aborted.forward_mps, aborted.yaw_rate_rps) == (0.0, 0.0)


def test_terminal_visual_loss_commit_and_impact_done_hold():
    subject = machine()
    enter_attack(subject)
    terminal = update(subject, 0.7, target_detected=True,
                      target_locked=True, depth_m=1.0,
                      bbox_area_ratio=0.3)
    assert terminal.state == P3.TERMINAL and terminal.forward_mps > 0.0
    assert update(subject, 1.0).state == P3.TERMINAL
    update(subject, 1.1, target_detected=True, depth_m=0.4,
           bbox_area_ratio=0.6)
    impact = update(subject, 1.7, target_detected=True, depth_m=0.4,
                    bbox_area_ratio=0.6)
    assert impact.state == P3.IMPACT and impact.forward_mps == 0.0
    done = update(subject, 1.8)
    assert done.state == P3.DONE and done.forward_mps == 0.0


def test_terminal_commit_is_bounded_and_abort_zeroes_output():
    subject = machine(terminal_commit_max_s=0.5)
    enter_attack(subject)
    update(subject, 0.7, target_detected=True, depth_m=1.0)
    assert update(subject, 1.3).state == P3.REACQUIRE
    aborted = update(subject, 1.4, abort_reason='emergency')
    assert aborted.state == P3.ABORT
    assert math.isclose(aborted.forward_mps, 0.0)


def test_full_deterministic_dry_run_transition_contract():
    subject = machine()
    sequence = []

    def step(now, expected_previous, expected_state, expected_reason, **kwargs):
        output = update(subject, now, **kwargs)
        sequence.append((output.previous_state, output.state, output.reason))
        assert output.previous_state == expected_previous
        assert output.state == expected_state
        assert output.reason == expected_reason
        return output

    step(0.0, P3.PRECHECK, P3.SEARCH, 'precheck_passed')
    search = update(subject, 0.1)
    assert search.state == P3.SEARCH
    assert search.forward_mps == 0.0
    assert search.yaw_rate_rps == 0.0  # initial heading acquisition hold
    right = step(
        0.2, P3.SEARCH, P3.ALIGN, 'target_confirmed',
        target_detected=True, target_locked=True, yaw_error_deg=10.0)
    assert right.yaw_rate_rps < 0.0
    update(subject, 0.3, target_detected=True, target_locked=True,
           yaw_error_deg=0.0)
    attack = step(
        0.7, P3.ALIGN, P3.ATTACK, 'alignment_held',
        target_detected=True, target_locked=True, yaw_error_deg=0.0)
    assert attack.forward_mps == 0.2
    update(subject, 0.8, target_detected=False, target_locked=False)
    lost = step(
        1.2, P3.ATTACK, P3.REACQUIRE,
        'target_loss_grace_expired', target_detected=False,
        target_locked=False)
    assert lost.forward_mps == 0.0
    step(
        1.3, P3.REACQUIRE, P3.ALIGN, 'target_reacquired',
        target_detected=True, target_locked=True, yaw_error_deg=0.0)
    update(subject, 1.4, target_detected=True, target_locked=True,
           yaw_error_deg=0.0)
    step(
        1.8, P3.ALIGN, P3.ATTACK, 'alignment_held',
        target_detected=True, target_locked=True, yaw_error_deg=0.0)
    terminal = step(
        1.9, P3.ATTACK, P3.TERMINAL, 'terminal_threshold',
        target_detected=True, target_locked=True, yaw_error_deg=0.0,
        depth_m=1.2, bbox_area_ratio=0.25)
    assert terminal.forward_mps == 0.25
    update(subject, 2.0, target_detected=True, target_locked=True,
           depth_m=0.45, bbox_area_ratio=0.55)
    step(
        2.6, P3.TERMINAL, P3.IMPACT, 'impact_evidence_confirmed',
        target_detected=True, target_locked=True, depth_m=0.45,
        bbox_area_ratio=0.55)
    done = step(2.7, P3.IMPACT, P3.DONE, 'impact_latched')
    assert done.forward_mps == 0.0 and done.yaw_rate_rps == 0.0


def test_critical_precheck_loss_aborts_after_precheck_and_latches_zero():
    for reason in ('servo8_invalid', 'hsv_detector_stale',
                   'camera_info_stale', 'registered_depth_stale'):
        subject = machine()
        update(subject, 0.0)
        aborted = update(
            subject, 0.1, precheck_ok=False,
            precheck_failure_reason=reason)
        assert aborted.state == P3.ABORT
        assert aborted.reason == reason
        assert aborted.forward_mps == 0.0
        assert update(subject, 1.0).state == P3.ABORT


def test_unconfirmed_or_invalid_depth_target_cannot_sustain_attack():
    subject = machine()
    enter_attack(subject)
    update(subject, 0.7, target_detected=True, target_locked=False,
           depth_m=-1.0)
    output = update(subject, 1.1, target_detected=True,
                    target_locked=False, depth_m=-1.0)
    assert output.state == P3.REACQUIRE
    assert output.forward_mps == 0.0


def test_terminal_hard_yaw_error_stops_forward_proposal():
    subject = machine()
    enter_attack(subject)
    update(subject, 0.7, target_detected=True, target_locked=True,
           depth_m=1.0, yaw_error_deg=0.0)
    output = update(subject, 0.8, target_detected=True,
                    target_locked=True, depth_m=1.0, yaw_error_deg=20.0)
    assert output.state == P3.TERMINAL
    assert output.forward_mps == 0.0
    assert abs(output.yaw_rate_rps) <= math.radians(25.0)


def test_camera_yaw_gain_has_explicit_rad_per_second_per_degree_units():
    subject = machine(yaw_gain=0.02, max_yaw_rate_deg_s=22.9183118)
    assert math.isclose(subject._yaw(4.77), -0.0954, abs_tol=1e-9)
    assert math.isclose(subject._yaw(2.25), -0.045, abs_tol=1e-9)
    assert math.isclose(subject._yaw(30.0), -0.4, rel_tol=1e-7)


def test_terminal_commit_budget_is_distance_aware_and_bounded():
    subject = machine(
        terminal_commit_min_s=1.5, terminal_commit_max_s=4.0,
        terminal_speed_mps=0.25, impact_depth_m=0.45,
        impact_confirm_s=0.5)
    assert math.isclose(subject._terminal_commit_budget(1.20), 3.5)
    assert math.isclose(subject._terminal_commit_budget(0.60), 1.5)
    assert math.isclose(subject._terminal_commit_budget(2.0), 4.0)


def test_terminal_from_one_point_two_meters_does_not_timeout_at_1_5_seconds():
    subject = machine()
    enter_attack(subject)
    entered = update(
        subject, 0.7, target_detected=True, target_locked=True,
        depth_m=1.2, bbox_area_ratio=0.25)
    assert entered.state == P3.TERMINAL
    assert math.isclose(subject.terminal_commit_budget_s, 3.5)
    still_terminal = update(
        subject, 2.3, target_detected=True, target_locked=True,
        depth_m=0.80, bbox_area_ratio=0.30)
    assert still_terminal.state == P3.TERMINAL


def test_diagnostic_false_true_resets_abort_and_latches_root_reason():
    subject = machine(search_timeout_s=0.5)
    lifecycle = DiagnosticP3Lifecycle(subject)
    assert lifecycle.set_active(False, 0.0) == (False, False)
    assert lifecycle.set_active(True, 0.1) == (True, False)
    started = subject.snapshot('diagnostic_simulation_started')
    assert started.state == P3.PRECHECK
    assert not started.request_guided
    assert not started.request_hold

    assert update(subject, 0.2).state == P3.SEARCH
    aborted = update(subject, 0.8, abort_reason='search_area_exhausted')
    assert aborted.previous_state == P3.SEARCH
    assert aborted.state == P3.ABORT
    assert aborted.reason == 'search_area_exhausted'
    assert aborted.abort_reason == 'search_area_exhausted'

    steady = update(subject, 0.9)
    assert steady.previous_state == P3.ABORT
    assert steady.state == P3.ABORT
    assert steady.reason == 'steady'
    assert steady.abort_reason == 'search_area_exhausted'

    assert lifecycle.set_active(False, 1.0) == (False, True)
    assert subject.state == P3.PRECHECK
    assert lifecycle.set_active(True, 1.1) == (True, False)
    restarted = subject.snapshot('diagnostic_simulation_started')
    assert restarted.state == P3.PRECHECK
    assert restarted.abort_reason == ''


def test_diagnostic_restart_clears_done_and_every_runtime_timer_latch():
    subject = machine()
    lifecycle = DiagnosticP3Lifecycle(subject)
    lifecycle.set_active(True, 0.0)
    subject.state = P3.DONE
    subject.entered_at = 10.0
    subject.aligned_since = 11.0
    subject.lost_since = 12.0
    subject.terminal_since = 13.0
    subject.impact_since = 14.0
    subject.last_yaw_sign = -1.0
    subject.latched_abort_reason = 'old_failure'

    lifecycle.set_active(False, 20.0)
    started, _ = lifecycle.set_active(True, 21.0)

    assert started
    assert subject.state == P3.PRECHECK
    assert subject.entered_at == 21.0
    assert subject.aligned_since is None
    assert subject.lost_since is None
    assert subject.terminal_since is None
    assert subject.impact_since is None
    assert subject.last_yaw_sign == 1.0
    assert subject.latched_abort_reason == ''
    output = subject.snapshot('diagnostic_simulation_started')
    assert output.forward_mps == 0.0
    assert output.yaw_rate_rps == 0.0
    assert not output.request_guided
    assert not output.request_hold
