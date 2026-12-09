from pathlib import Path

import pytest
import yaml

from mission_interfaces.msg import MissionState

from mission_control.mission_state_contract import (
    MISSION_STATE_NAMES, mission_state_name)
from mission_control.parkur3_motion_policy import decide_motion
from mission_control.parkur3_readiness import (
    ReadinessInputs, evaluate_readiness, production_states_consistent)


def bench_inputs(**overrides):
    values = dict(
        mavros_connected=True, fcu_state_fresh=True,
        vehicle_armed=False, actual_mode='HOLD', expected_mode='GUIDED',
        fcu_feedback_fresh=True, imu_fresh=True, heading_fresh=True,
        velocity_fresh=True, guidance_fresh=True,
        hsv_heartbeat_fresh=True, target_contract_valid=True,
        target_acquired=False, estimator_health_available=False,
        estimator_health_fresh=False, estimator_healthy=False,
        estimator_blocking_reason='estimator_status_stale',
        estimator_flags=0, outdoor_velocity_quality_validated=False,
        gps_ekf_outdoor_validated=False,
        estimator_health_contract_validated=False,
        mission_state_fresh=True,
        mission_state='PARKUR3_SEARCH', guidance_state='PARKUR3_SEARCH',
        diagnostic_simulation_active=False)
    values.update(overrides)
    return ReadinessInputs(**values)


def test_all_bench_transport_fresh_is_ready_in_hold_disarmed():
    result = evaluate_readiness(bench_inputs())
    assert result.bench_ready
    assert not result.field_motion_ready
    assert 'vehicle_not_armed' in result.field_blocking_reasons
    assert 'expected_mode_invalid' in result.field_blocking_reasons


@pytest.mark.parametrize(('field', 'reason'), (
    ('mavros_connected', 'mavros_disconnected'),
    ('fcu_state_fresh', 'fcu_state_stale'),
    ('fcu_feedback_fresh', 'fcu_feedback_stale'),
    ('imu_fresh', 'imu_stale'),
    ('heading_fresh', 'heading_stale'),
    ('velocity_fresh', 'velocity_transport_stale'),
    ('guidance_fresh', 'guidance_stale'),
    ('hsv_heartbeat_fresh', 'hsv_heartbeat_stale'),
    ('target_contract_valid', 'target_contract_invalid'),
))
def test_each_bench_prerequisite_fails_with_structured_reason(field, reason):
    result = evaluate_readiness(bench_inputs(**{field: False}))
    assert not result.bench_ready
    assert reason in result.bench_blocking_reasons


def test_target_acquisition_is_separate_from_system_bench_readiness():
    absent = evaluate_readiness(bench_inputs(target_acquired=False))
    acquired = evaluate_readiness(bench_inputs(target_acquired=True))
    assert absent.bench_ready and acquired.bench_ready


def test_numeric_zero_maps_to_boot_and_every_wire_enum_has_a_name():
    assert MissionState.STATE_BOOT == 0
    assert mission_state_name(0) == 'BOOT'
    expected_values = set(range(MissionState.STATE_BOOT,
                                MissionState.STATE_PARKUR3_ABORT + 1))
    assert set(MISSION_STATE_NAMES) == expected_values
    assert all(MISSION_STATE_NAMES[value] for value in expected_values)


def test_unknown_mission_enum_is_deterministic_and_nonempty():
    assert mission_state_name(255) == 'UNKNOWN_255'


def test_boot_and_diagnostic_precheck_do_not_break_bench_readiness():
    result = evaluate_readiness(bench_inputs(
        mission_state='BOOT', guidance_state='PARKUR3_PRECHECK',
        diagnostic_simulation_active=True))
    assert result.bench_ready
    assert not result.state_consistent
    assert not result.field_motion_ready
    assert 'diagnostic_simulation_active' in result.field_blocking_reasons


def test_parent_parkur3_matches_production_substate_only():
    assert production_states_consistent('PARKUR3', 'PARKUR3_SEARCH')
    assert production_states_consistent('PARKUR3', 'PARKUR3_ATTACK')
    assert not production_states_consistent('READY', 'PARKUR3_SEARCH')
    assert not production_states_consistent('PARKUR3', 'DONE_HOLD')


def test_precheck_and_guided_ready_accept_search_handshake_without_motion():
    assert production_states_consistent(
        'PARKUR3_PRECHECK', 'PARKUR3_SEARCH')
    assert production_states_consistent(
        'PARKUR3_GUIDED_READY', 'PARKUR3_SEARCH')


def test_stale_mission_state_is_field_only_blocker():
    result = evaluate_readiness(bench_inputs(mission_state_fresh=False))
    assert result.bench_ready
    assert not result.state_consistent
    assert 'mission_state_stale' in result.field_blocking_reasons


def test_estimator_unavailable_and_outdoor_validation_are_field_blockers():
    result = evaluate_readiness(bench_inputs())
    assert 'estimator_health_unavailable' in result.field_blocking_reasons
    assert ('outdoor_velocity_quality_not_validated' in
            result.field_blocking_reasons)
    assert ('gps_ekf_outdoor_validation_pending' in
            result.field_blocking_reasons)


def test_field_requires_guided_armed_consistent_state_and_validations():
    ready = evaluate_readiness(bench_inputs(
        vehicle_armed=True, actual_mode='GUIDED', target_acquired=True,
        estimator_health_available=True, estimator_healthy=True,
        outdoor_velocity_quality_validated=True,
        gps_ekf_outdoor_validated=True,
        estimator_health_contract_validated=True))
    assert ready.expected_mode_valid
    assert ready.state_consistent
    assert ready.field_motion_ready

    mismatch = evaluate_readiness(bench_inputs(
        vehicle_armed=True, actual_mode='GUIDED',
        estimator_health_available=True, estimator_healthy=True,
        outdoor_velocity_quality_validated=True,
        gps_ekf_outdoor_validated=True,
        estimator_health_contract_validated=True,
        guidance_state='PARKUR3_ALIGN'))
    assert not mismatch.field_motion_ready
    assert 'mission_guidance_state_mismatch' in mismatch.field_blocking_reasons


def motion_decision(enable_motion, command_allowed):
    return decide_motion(
        enable_motion=enable_motion, command_allowed=command_allowed,
        mavros_connected=True, vehicle_armed=True,
        fcu_mode='GUIDED', expected_mode='GUIDED',
        mission_state='PARKUR3_ATTACK', guidance_state='PARKUR3_ATTACK',
        guidance_age_s=0.01, guidance_timeout_s=0.4,
        guidance_data_fresh=True, proposed_forward=0.5,
        proposed_yaw=0.1, max_forward_speed_mps=0.5,
        max_yaw_rate_rad_s=0.4)


def test_readiness_true_cannot_bypass_physical_motion_gates():
    inputs = bench_inputs(
        vehicle_armed=True, actual_mode='GUIDED',
        estimator_health_available=True, estimator_healthy=True,
        outdoor_velocity_quality_validated=True,
        gps_ekf_outdoor_validated=True,
        estimator_health_contract_validated=True,
        mission_state='PARKUR3_ATTACK', guidance_state='PARKUR3_ATTACK')
    assert evaluate_readiness(inputs).field_motion_ready
    motion_disabled = motion_decision(False, True)
    command_disallowed = motion_decision(True, False)
    assert motion_disabled.blocked and motion_disabled.forward == 0.0
    assert motion_disabled.yaw == 0.0
    assert command_disallowed.blocked and command_disallowed.forward == 0.0
    assert command_disallowed.yaw == 0.0


def test_readiness_node_has_no_command_or_service_interface():
    source = (Path(__file__).parents[1] / 'mission_control' /
              'parkur3_readiness_node.py').read_text(encoding='utf-8')
    assert source.count('create_publisher') == 1
    assert "'/parkur3/readiness'" in source
    assert 'create_client' not in source
    assert 'create_service' not in source
    forbidden = (
        'SetMode', 'CommandBool', 'CommandLong', 'OverrideRCIn',
        '/mavros/setpoint_', '/mavros/cmd/arming', '/mavros/rc/override',
        'geometry_msgs.msg import Twist')
    assert not any(item in source for item in forbidden)


@pytest.mark.parametrize('config_name', (
    'mission_params.yaml', 'mission_params_dryrun.yaml'))
def test_readiness_config_defaults_are_diagnostic_only(config_name):
    config_path = (Path(__file__).parents[1] / 'config' / config_name)
    config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    manager = config['mission_manager_node']['ros__parameters']
    adapter = config['parkur3_motion_adapter_node']['ros__parameters']
    readiness = config['parkur3_readiness_node']['ros__parameters']
    assert manager['manage_flight_mode'] is False
    assert manager['enable_motion'] is False
    assert manager['enable_setpoint_publish'] is False
    assert manager['p2_send_guided_target'] is False
    assert adapter['enable_motion'] is False
    assert adapter['command_allowed'] is False
    assert readiness['expected_mode'] == 'GUIDED'
    assert readiness['mission_state_timeout_s'] == 0.5
    assert readiness['ekf_status_topic'] == '/parkur3/ekf_status'
    assert readiness['estimator_health_timeout_s'] == 1.5
    assert readiness['outdoor_velocity_quality_validated'] is False
    assert readiness['gps_ekf_outdoor_validated'] is False
    assert readiness['estimator_health_contract_validated'] is False
    assert readiness['field_test_runtime_validation'] is False


def runtime_inputs(**overrides):
    values = dict(
        vehicle_armed=True, actual_mode='GUIDED',
        estimator_health_available=True, estimator_health_fresh=True,
        estimator_healthy=True, estimator_blocking_reason='',
        field_test_runtime_validation=True)
    values.update(overrides)
    return bench_inputs(**values)


def test_runtime_validation_healthy_guided_armed_fresh_passes_without_manual_flags():
    result = evaluate_readiness(runtime_inputs())
    assert result.field_test_runtime_validation_active
    assert result.runtime_validation_passed
    assert result.field_motion_ready
    assert not result.runtime_validation_blocking_reasons


@pytest.mark.parametrize(('overrides', 'reason'), (
    ({'estimator_flags': 32768}, 'ekf_reject_flag_active'),
    ({'estimator_health_fresh': False}, 'estimator_health_stale'),
    ({'actual_mode': 'HOLD'}, 'expected_mode_invalid'),
    ({'vehicle_armed': False}, 'vehicle_not_armed'),
    ({'hsv_heartbeat_fresh': False}, 'hsv_heartbeat_stale'),
    ({'target_contract_valid': False}, 'target_contract_invalid'),
    ({'guidance_state': 'PARKUR3_ALIGN'},
     'mission_guidance_state_mismatch'),
))
def test_runtime_validation_fails_closed(overrides, reason):
    result = evaluate_readiness(runtime_inputs(**overrides))
    assert not result.runtime_validation_passed
    assert not result.field_motion_ready
    assert reason in result.runtime_validation_blocking_reasons


def test_gps_glitch_cannot_be_hidden_by_healthy_boolean():
    result = evaluate_readiness(runtime_inputs(
        estimator_flags=32768, estimator_healthy=True,
        estimator_blocking_reason=''))
    assert not result.field_motion_ready


def test_readiness_uses_runtime_ardurover_ekf_health_not_common_topic():
    source = (Path(__file__).parents[1] / 'mission_control' /
              'parkur3_readiness_node.py').read_text(encoding='utf-8')
    assert 'ArduRoverEkfStatus' in source
    assert 'estimator.estimator_healthy' in source
    assert 'estimator_healthy=False' not in source
    assert '/mavros/estimator_status' not in source


def test_diagnostic_controller_state_is_not_field_consistency_source():
    node_source = (Path(__file__).parents[1] / 'mission_control' /
                   'parkur3_readiness_node.py').read_text(encoding='utf-8')
    guidance_source = (Path(__file__).parents[1] / 'mission_control' /
                       'parkur3_guidance_node.py').read_text(encoding='utf-8')
    assert 'guidance.production_p3_state' in node_source
    assert 'guidance.controller_state)' not in node_source.split(
        'guidance_state=', 1)[1].split('))', 1)[0]
    assert 'status.production_p3_state = self.production_p3.state' in (
        guidance_source)
