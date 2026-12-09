"""Pure policy and production-authority tests for Parkur-3 motion."""

from pathlib import Path
import math

import pytest

from mission_control.parkur3_motion_policy import decide_motion, zero_flush_step
from mission_control.mission_state_contract import mission_state_name


ROOT = Path(__file__).parents[1]


def allowed(**overrides):
    values = dict(
        enable_motion=True, command_allowed=True, mavros_connected=True,
        vehicle_armed=True,
        fcu_mode='GUIDED', expected_mode='GUIDED',
        mission_state='PARKUR3_ATTACK', guidance_state='PARKUR3_ATTACK',
        guidance_age_s=0.01, guidance_timeout_s=0.40,
        guidance_data_fresh=True, proposed_forward=0.3, proposed_yaw=0.2,
        max_forward_speed_mps=0.5, max_yaw_rate_rad_s=0.4)
    values.update(overrides)
    return decide_motion(**values)


@pytest.mark.parametrize(('field', 'value', 'reason'), [
    ('enable_motion', False, 'motion_disabled'),
    ('command_allowed', False, 'command_not_allowed'),
    ('mavros_connected', False, 'mavros_disconnected'),
    ('vehicle_armed', False, 'vehicle_disarmed'),
    ('fcu_mode', 'AUTO', 'wrong_mode'),
    ('guidance_age_s', 0.41, 'guidance_stale'),
    ('guidance_data_fresh', False, 'hsv_data_stale'),
])
def test_safety_gates(field, value, reason):
    result = allowed(**{field: value})
    assert result.blocked and result.reason == reason
    assert (result.forward, result.yaw) == (0.0, 0.0)


@pytest.mark.parametrize(('state', 'forward', 'yaw'), [
    ('PARKUR3_PRECHECK', 0.0, 0.0),
    ('PARKUR3_SEARCH', 0.0, 0.2),
    ('PARKUR3_ALIGN', 0.0, 0.2),
    ('PARKUR3_ATTACK', 0.3, 0.2),
    ('PARKUR3_REACQUIRE', 0.0, 0.2),
    ('PARKUR3_TERMINAL_ATTACK', 0.3, 0.2),
    ('PARKUR3_IMPACT_CONFIRMED', 0.0, 0.0),
    ('DONE_HOLD', 0.0, 0.0),
    ('PARKUR3_ABORT', 0.0, 0.0),
])
def test_state_mapping(state, forward, yaw):
    result = allowed(mission_state=state, guidance_state=state)
    assert result.forward == pytest.approx(forward)
    assert result.yaw == pytest.approx(yaw)


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_malformed_proposal_blocks(bad):
    assert allowed(proposed_yaw=bad).reason == 'malformed_guidance'


def test_negative_forward_is_clamped_without_reverse():
    assert allowed(proposed_forward=-1.0).forward == 0.0


def test_forward_and_yaw_limits():
    result = allowed(proposed_forward=4.0, proposed_yaw=-2.0)
    assert result.forward == 0.5
    assert result.yaw == -0.4


def test_yaw_sign_is_not_inverted():
    assert allowed(proposed_yaw=0.2).yaw > 0.0   # left / CCW
    assert allowed(proposed_yaw=-0.2).yaw < 0.0  # right / CW
    assert allowed(proposed_yaw=0.0).yaw == 0.0


def test_state_mismatch_blocks():
    assert allowed(guidance_state='PARKUR3_ALIGN').reason == 'state_mismatch'


def test_boot_and_unknown_use_canonical_nonempty_mapping():
    assert mission_state_name(0) == 'BOOT'
    assert mission_state_name(255) == 'UNKNOWN_255'


def test_parent_parkur3_accepts_production_substate_contract():
    attack = allowed(
        mission_state='PARKUR3', guidance_state='PARKUR3_ATTACK')
    search = allowed(
        mission_state='PARKUR3', guidance_state='PARKUR3_SEARCH')
    assert not attack.blocked and attack.forward == pytest.approx(0.3)
    assert not search.blocked and search.forward == pytest.approx(0.0)
    assert search.yaw == pytest.approx(0.2)


def test_diagnostic_simulation_can_never_authorize_motion():
    result = allowed(diagnostic_simulation_active=True)
    assert result.blocked
    assert result.reason == 'diagnostic_simulation_active'
    assert (result.forward, result.yaw) == (0.0, 0.0)


@pytest.mark.parametrize('state', (
    'PARKUR3_PRECHECK', 'PARKUR3_GUIDED_READY',
    'PARKUR3_IMPACT_CONFIRMED',
    'DONE_HOLD', 'PARKUR3_ABORT'))
def test_non_motion_states_are_fail_closed(state):
    result = allowed(mission_state=state, guidance_state=state)
    assert result.blocked
    assert result.reason == 'invalid_mission_state'
    assert (result.forward, result.yaw) == (0.0, 0.0)


def test_adapter_is_only_production_velocity_publisher():
    launch = (ROOT / 'launch/mission_bringup.launch.py').read_text()
    adapter = (ROOT / 'mission_control/parkur3_motion_adapter_node.py').read_text()
    assert "executable='parkur3_motion_adapter_node'" in launch
    assert "executable='kamikaze_node'" not in launch
    assert 'MAVROS_SETPOINT_VEL' in adapter
    assert launch.count("executable='parkur3_motion_adapter_node'") == 1


def test_adapter_uses_canonical_mission_and_production_guidance_state():
    adapter = (ROOT / 'mission_control/parkur3_motion_adapter_node.py').read_text()
    assert 'mission_state_name(msg.state)' in adapter
    assert 'self.guidance.production_p3_state' in adapter
    assert 'self.guidance.controller_state' not in adapter
    assert 'self.guidance.simulate_p3_active' in adapter
    assert 'mission_state_received_at' in adapter
    assert 'mission_state_timeout_s' in adapter


def test_mode_and_vehicle_authorities_are_separated():
    adapter = (ROOT / 'mission_control/parkur3_motion_adapter_node.py').read_text()
    manager = (ROOT / 'mission_control/mission_manager_node.py').read_text()
    forbidden = ('SetMode(', "'/mavros/set_mode'", "'/mavros/cmd/arming'",
                 "'/mavros/rc/override'", 'OverrideRCIn(', 'CommandLong(')
    assert all(token not in adapter for token in forbidden)
    assert "'/mavros/set_mode'" in manager


def test_adapter_does_not_duplicate_terminal_or_impact_logic():
    adapter = (ROOT / 'mission_control/parkur3_motion_adapter_node.py').read_text()
    assert 'terminal_depth' not in adapter
    assert 'terminal_bbox' not in adapter
    assert 'impact_depth' not in adapter
    assert 'impact_bbox' not in adapter


def test_production_defaults_are_closed():
    config = (ROOT / 'config/mission_params.yaml').read_text()
    section = config.split('parkur3_motion_adapter_node:', 1)[1].split(
        '# LEGACY/TEST ONLY', 1)[0]
    assert 'enable_motion: false' in section
    assert 'command_allowed: false' in section


def test_three_cycle_zero_flush_then_silent():
    publish, streaming, remaining = zero_flush_step(False, 0, True, 3)
    assert not publish and streaming and remaining == 3
    observed = []
    for _ in range(4):
        publish, streaming, remaining = zero_flush_step(
            streaming, remaining, False, 3)
        observed.append(publish)
    assert observed == [True, True, True, False]
    assert not streaming and remaining == 0


@pytest.mark.parametrize(('kwargs', 'reason'), (
    ({'readiness_fresh': False}, 'readiness_stale'),
    ({'runtime_validation_active': False},
     'runtime_validation_inactive'),
    ({'runtime_validation_passed': False},
     'runtime_validation_failed'),
    ({'field_motion_ready': False}, 'field_motion_not_ready'),
))
def test_runtime_readiness_or_process_failure_never_emits_nonzero(kwargs,
                                                                  reason):
    gates = dict(
        runtime_validation_required=True, readiness_fresh=True,
        runtime_validation_active=True, runtime_validation_passed=True,
        field_motion_ready=True)
    gates.update(kwargs)
    result = allowed(**gates)
    assert result.blocked and result.reason == reason
    assert (result.forward, result.yaw) == (0.0, 0.0)


def test_runtime_failure_triggers_configured_zero_flush():
    result = allowed(
        runtime_validation_required=True, readiness_fresh=True,
        runtime_validation_active=True, runtime_validation_passed=False,
        field_motion_ready=False)
    assert result.blocked and (result.forward, result.yaw) == (0.0, 0.0)
    publish, streaming, remaining = zero_flush_step(True, 3, False, 3)
    assert publish and streaming and remaining == 2
