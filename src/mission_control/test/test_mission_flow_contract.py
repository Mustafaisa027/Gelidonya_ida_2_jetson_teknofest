from types import SimpleNamespace
from pathlib import Path

from mission_control.mission_flow_contract import (
    accept_reached_event, coordinate_is_valid, p2_target_authority,
    p2_obstacle_sensor_authority, mode_handshake_status, mode_retry_allowed,
    mission_at_start, mission_start_allowed, p3_done_hold_allowed,
    validate_course_mission,
)
from mission_control.mission_manager_node import target_color_update_allowed


MANAGER_SOURCE = (
    Path(__file__).parents[1] /
    'mission_control/mission_manager_node.py')


def wp(lat, lon, command=16):
    return SimpleNamespace(x_lat=lat, y_long=lon, command=command)


def minimum_mission():
    return [wp(0.0, 0.0)] + [wp(41.0 + i / 1000.0, 29.0) for i in range(1, 6)]


def test_missing_mission_stays_invalid_for_boot():
    valid, reason, _ = validate_course_mission([], 5, 0)
    assert not valid and reason == 'missing_seq_5'


def test_mission_without_required_final_wp_stays_invalid_for_boot():
    valid, reason, _ = validate_course_mission(minimum_mission()[:-1], 5, 0)
    assert not valid and reason == 'missing_seq_5'


def test_exact_minimum_valid_mission_and_off_by_one_mapping():
    mission = minimum_mission()
    valid, reason, targets = validate_course_mission(mission, 5, 1)
    assert valid and reason == 'valid'
    assert len(mission) == 6
    assert targets[1] == (41.001, 29.0)  # WP1 is MAVROS list index/seq 1
    assert targets[4] == (41.004, 29.0)  # WP4 transition event
    assert targets[5] == (41.005, 29.0)  # WP5 Parkur-2 destination


def test_new_session_requires_fcu_mission_at_home_or_first_navigation_item():
    assert mission_at_start(0)
    assert mission_at_start(1)
    for seq in (-1, 2, 4, 5, 6):
        assert not mission_at_start(seq)
    assert mission_start_allowed(
        armed=True, actual_mode='AUTO', at_start=True,
        target_color_required=True, target_color_ready=True)
    assert not mission_start_allowed(
        armed=True, actual_mode='AUTO', at_start=False,
        target_color_required=True, target_color_ready=True)


def test_malformed_and_current_seq_out_of_range_fail_closed():
    mission = minimum_mission()
    mission[3] = wp(float('nan'), 29.0)
    assert validate_course_mission(mission, 5, 1)[1] == 'malformed_seq_3'
    assert validate_course_mission(minimum_mission(), 5, 6)[1] == (
        'current_seq_out_of_range')
    mission = minimum_mission()
    mission[2] = wp(41.002, 29.0, command=183)
    assert validate_course_mission(mission, 5, 1)[1] == (
        'non_nav_waypoint_seq_2')


def test_wp4_and_wp5_events_are_exactly_once_and_out_of_range_is_rejected():
    seen = set()
    args = dict(mission_valid=True, mission_fresh=True, connected=True,
                final_seq=5, seen=seen)
    for seq in (1, 2, 3, 4):
        assert accept_reached_event(seq, **args)
    assert not accept_reached_event(4, **args)
    assert accept_reached_event(5, **args)
    assert not accept_reached_event(5, **args)
    assert not accept_reached_event(6, **args)


def test_stale_mission_or_disconnect_reached_event_fails_closed():
    for fresh, connected in ((False, True), (True, False)):
        seen = set()
        assert not accept_reached_event(
            4, True, fresh, connected, 5, seen)
        assert seen == set()


def test_parkur2_cannot_jump_from_wp4_or_duplicate_wp5():
    seen = set()
    args = dict(mission_valid=True, mission_fresh=True, connected=True,
                final_seq=5, seen=seen)
    assert not accept_reached_event(5, **args)
    for seq in (1, 2, 3, 4):
        assert accept_reached_event(seq, **args)
    assert 5 not in seen
    assert accept_reached_event(5, **args)
    assert not accept_reached_event(5, **args)


def test_source_requires_expected_modes_before_p1_or_p2_finish_transition():
    source = MANAGER_SOURCE.read_text(encoding='utf-8')
    assert 'self.flight_mode.upper() == self.parkur1_mode.upper()' in source
    assert 'self.flight_mode.upper() == self.parkur2_mode.upper()' in source
    assert 'self.p2_target_issued and' in source


def authority(**overrides):
    values = dict(
        in_parkur2=True, connected=True, armed=True, mission_valid=True,
        mission_session_valid=True, guided_confirmed=True,
        send_target=True, setpoint_publish=True, operator_override=False,
        emergency=False, target_valid=True, obstacle_fresh=True,
        obstacle_output_fresh=True)
    values.update(overrides)
    return p2_target_authority(**values)


def test_p2_authority_requires_guided_and_only_parkur2():
    assert authority() == (True, 'ready')
    assert authority(in_parkur2=False) == (False, 'wrong_state')
    assert authority(guided_confirmed=False) == (
        False, 'guided_not_confirmed')


def test_p2_sensor_authority_is_separate_from_guided_target_authority():
    sensor = dict(
        in_parkur2=True, connected=True, pipeline_fresh=True,
        operator_override=False, emergency=False)
    # The sensor contract has no actual-mode input: AUTO and GUIDED produce the
    # same result, while target authority remains blocked without GUIDED.
    assert p2_obstacle_sensor_authority(**sensor) == (True, 'ready')
    assert authority(guided_confirmed=False) == (
        False, 'guided_not_confirmed')
    assert p2_obstacle_sensor_authority(
        **{**sensor, 'in_parkur2': False}) == (False, 'wrong_state')


def test_overall_done_hold_requires_p3_impact_guidance_and_actual_hold():
    assert not p3_done_hold_allowed(
        impact_confirmed=False, guidance_done=True, actual_mode='HOLD')
    assert not p3_done_hold_allowed(
        impact_confirmed=True, guidance_done=False, actual_mode='HOLD')
    assert not p3_done_hold_allowed(
        impact_confirmed=True, guidance_done=True, actual_mode='GUIDED')
    assert p3_done_hold_allowed(
        impact_confirmed=True, guidance_done=True, actual_mode='HOLD')


def test_target_color_is_session_locked_and_reset_can_accept_new_color():
    from mission_interfaces.msg import TargetColor
    assert target_color_update_allowed(False, TargetColor.GREEN)
    assert not target_color_update_allowed(True, TargetColor.RED)
    assert not target_color_update_allowed(False, TargetColor.UNKNOWN)
    # armed->disarmed reset makes locked=False, permitting the next session.
    assert target_color_update_allowed(False, TargetColor.BLACK)


def test_invalid_or_stale_mission_and_missing_wp5_block_target():
    assert authority(mission_valid=False) == (False, 'mission_invalid')
    assert authority(mission_session_valid=False) == (
        False, 'mission_session_stale')
    assert authority(target_valid=False) == (False, 'target_invalid')


def test_override_emergency_and_stale_obstacle_block_target():
    assert authority(operator_override=True) == (False, 'operator_override')
    assert authority(emergency=True) == (False, 'emergency')
    assert authority(obstacle_fresh=False) == (
        False, 'obstacle_input_stale')
    assert authority(obstacle_output_fresh=False) == (
        False, 'obstacle_output_stale')


def test_disarm_blocks_p2_target_authority():
    assert authority(armed=False) == (False, 'vehicle_disarmed')


def test_both_independent_publish_gates_are_required():
    assert authority(send_target=False) == (False, 'p2_target_disabled')
    assert authority(setpoint_publish=False) == (
        False, 'setpoint_publish_disabled')


def test_target_coordinate_finite_validation():
    assert coordinate_is_valid(41.0, 29.0)
    assert not coordinate_is_valid(float('nan'), 29.0)
    assert not coordinate_is_valid(91.0, 29.0)
    assert not coordinate_is_valid(0.0, 0.0)


def test_p2_finish_and_hold_pause_are_fail_closed_in_source():
    source = MANAGER_SOURCE.read_text(encoding='utf-8')
    assert 'self.parkur2_last_wp in self.reached_seqs' in source
    assert 'not self._gps_fresh()' in source
    assert 'elapsed >= self.p2_finish_confirm_s' in source
    assert 'MissionState.STATE_HOLD_OR_SAFE_PAUSE' in source
    assert "if self.flight_mode.upper() == 'HOLD':" in source
    assert 'elapsed >= clear_wait' in source
    assert 'self.safe_pause_s, self.p2_obstacle_clear_wait_s' in source


def test_four_mode_transfers_require_actual_fcu_confirmation():
    for actual, expected in (
            ('AUTO', 'GUIDED'), ('GUIDED', 'HOLD'),
            ('HOLD', 'GUIDED'), ('GUIDED', 'HOLD')):
        assert mode_handshake_status(
            connected=True, actual_mode=actual, expected_mode=expected,
            operator_override=False) == (False, 'actual_mode_mismatch')
        assert mode_handshake_status(
            connected=True, actual_mode=expected, expected_mode=expected,
            operator_override=False) == (True, 'confirmed')


def test_each_mode_transfer_disconnect_and_override_fail_closed():
    for expected in ('AUTO', 'GUIDED', 'HOLD'):
        assert mode_handshake_status(
            connected=False, actual_mode=expected, expected_mode=expected,
            operator_override=False)[1] == 'mavros_disconnected'
        assert mode_handshake_status(
            connected=True, actual_mode=expected, expected_mode=expected,
            operator_override=True)[1] == 'operator_override'


def test_mode_retry_engine_is_bounded_and_interval_limited():
    base = dict(connected=True, elapsed_s=1.0, timeout_s=5.0,
                retry_count=1, max_retries=3, since_last_s=1.0,
                retry_interval_s=1.0)
    assert mode_retry_allowed(**base)
    assert not mode_retry_allowed(**{**base, 'connected': False})
    assert not mode_retry_allowed(**{**base, 'elapsed_s': 5.1})
    assert not mode_retry_allowed(**{**base, 'retry_count': 3})
    assert not mode_retry_allowed(**{**base, 'since_last_s': 0.9})


def test_control_transfer_source_contracts_are_ordered_and_isolated():
    source = MANAGER_SOURCE.read_text(encoding='utf-8')
    assert 'self._set_avoidance(False)' in source
    assert 'self.p2_obstacle_authority_start' in source
    assert 'self.p2_obstacle_clear_wait_s' in source
    assert 'MissionState.STATE_PARKUR3_GUIDED_READY' in source
    assert "self._set_mode('HOLD')" in source


def test_wp5_finish_is_nonterminal_and_preserves_obstacles_until_hold():
    source = MANAGER_SOURCE.read_text(encoding='utf-8')
    p2 = source[source.index(
        'elif self.state == MissionState.STATE_PARKUR2:'):]
    finish_at = p2.index('MissionState.STATE_PARKUR2_FINISH_DETECTED')
    assert finish_at < p2.index(
        'elif self.state == MissionState.STATE_PARKUR2_FINISH_DETECTED:')
    finish_entry = source[source.index(
        'elif new_state == MissionState.STATE_PARKUR2_FINISH_DETECTED:'):]
    assert 'self.p2_target_issued = False' in finish_entry
    assert 'self.p2_target_authority_ready = False' in finish_entry
    assert 'MissionState.STATE_DONE_HOLD' not in p2[:finish_at]

    hold = source[source.index(
        'elif self.state == MissionState.STATE_HOLD_OR_SAFE_PAUSE:'):]
    hold_confirm = hold.index("if self.flight_mode.upper() == 'HOLD':")
    avoidance_off = hold.index('self._set_avoidance(False)')
    precheck = hold.index('MissionState.STATE_PARKUR3_PRECHECK')
    assert hold_confirm < avoidance_off < precheck
    assert 'elapsed >= clear_wait' in hold[:precheck]


def test_disarm_session_reset_allows_wp1_again_in_same_process():
    seen = set()
    args = dict(mission_valid=True, mission_fresh=True, connected=True,
                final_seq=5, seen=seen)
    for seq in (1, 2, 3, 4):
        assert accept_reached_event(seq, **args)
    seen.clear()  # _reset_mission_session clears this on armed->disarmed.
    assert accept_reached_event(1, **args)

    source = MANAGER_SOURCE.read_text(encoding='utf-8')
    assert 'was_armed and not self.armed' in source
    assert 'self._reset_mission_session()' in source
    reset = source[source.index('def _reset_mission_session'):]
    assert 'self.reached_seqs.clear()' in reset
    assert 'self.last_reached_wp = -1' in reset
    assert 'self.operator_override = False' in reset
