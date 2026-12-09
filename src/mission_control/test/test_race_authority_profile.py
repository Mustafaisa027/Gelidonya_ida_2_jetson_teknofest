"""Static proofs for the explicit, manually selected race profile."""

from pathlib import Path

import yaml

from mission_control.mission_flow_contract import (
    critical_heartbeat_stale, p2_target_authority)
from mission_control.mission_manager_node import mode_request_allowed
from mission_control.parkur3_motion_policy import decide_motion


ROOT = Path(__file__).parents[1]
SAFE = ROOT / 'config/mission_params.yaml'
RACE = ROOT / 'config/mission_params_race_authorized.yaml'
RACE_LAUNCH = ROOT / 'launch/system_bringup_race_authorized.launch.py'
SYSTEM_LAUNCH = ROOT / 'launch/system_bringup.launch.py'
SERVICE = ROOT.parents[1] / 'deploy/gelidonya-mission.service'

ALLOWED_DIFFS = {
    ('mission_manager_node', 'ros__parameters', 'require_target_color'):
        (False, True),
    ('mission_manager_node', 'ros__parameters', 'manage_flight_mode'):
        (False, True),
    ('mission_manager_node', 'ros__parameters', 'enable_setpoint_publish'):
        (False, True),
    ('mission_manager_node', 'ros__parameters', 'p2_send_guided_target'):
        (False, True),
    ('parkur3_motion_adapter_node', 'ros__parameters', 'enable_motion'):
        (False, True),
    ('parkur3_motion_adapter_node', 'ros__parameters', 'command_allowed'):
        (False, True),
    ('parkur3_motion_adapter_node', 'ros__parameters',
     'max_forward_speed_mps'): (0.5, 0.2),
    ('parkur3_motion_adapter_node', 'ros__parameters',
     'max_yaw_rate_rad_s'): (0.4, 0.2),
    ('parkur3_readiness_node', 'ros__parameters',
     'field_test_runtime_validation'): (False, True),
}


def flatten(value, path=()):
    result = {}
    if isinstance(value, dict):
        for key, child in value.items():
            result.update(flatten(child, path + (key,)))
    else:
        result[path] = value
    return result


def test_race_profile_diff_is_exactly_authority_whitelist():
    safe = flatten(yaml.safe_load(SAFE.read_text()))
    race = flatten(yaml.safe_load(RACE.read_text()))
    differences = {
        path: (safe.get(path), race.get(path))
        for path in safe.keys() | race.keys()
        if safe.get(path) != race.get(path)
    }
    assert differences == ALLOWED_DIFFS


def test_safe_profile_five_physical_authority_gates_remain_closed():
    safe = yaml.safe_load(SAFE.read_text())
    manager = safe['mission_manager_node']['ros__parameters']
    adapter = safe['parkur3_motion_adapter_node']['ros__parameters']
    assert manager['manage_flight_mode'] is False
    assert manager['enable_setpoint_publish'] is False
    assert manager['p2_send_guided_target'] is False
    assert adapter['enable_motion'] is False
    assert adapter['command_allowed'] is False
    assert manager['enable_motion'] is False


def test_race_wrapper_reuses_exact_system_topology_and_only_race_params():
    launch = RACE_LAUNCH.read_text()
    assert 'system_bringup.launch.py' in launch
    assert 'mission_params_race_authorized.yaml' in launch
    assert "Node(" not in launch
    assert SYSTEM_LAUNCH.is_file()


def test_systemd_remains_on_safe_system_bringup():
    service = SERVICE.read_text()
    assert 'system_bringup.launch.py' in service
    assert 'system_bringup_race_authorized.launch.py' not in service


def test_critical_heartbeat_faults_are_deterministic():
    assert not critical_heartbeat_stale(
        active=True, age_s=0.49, timeout_s=0.50)
    assert critical_heartbeat_stale(
        active=True, age_s=0.51, timeout_s=0.50)
    assert not critical_heartbeat_stale(
        active=False, age_s=float('inf'), timeout_s=0.50)


def test_fault_hold_request_obeys_safe_vs_race_mode_gate():
    assert not mode_request_allowed(False, 'HOLD', False)
    assert mode_request_allowed(True, 'HOLD', False)
    assert not mode_request_allowed(True, 'HOLD', True)


def test_failure_and_single_authority_interlocks_exist_in_manager():
    source = (ROOT / 'mission_control/mission_manager_node.py').read_text()
    assert 'critical_obstacle_output_stale' in source
    assert 'motion adapter heartbeat stale' in source
    assert 'STATE_HOLD_OR_SAFE_PAUSE' in source
    assert 'STATE_PARKUR3_ABORT' in source
    assert 'self.state == MissionState.STATE_PARKUR2' in source
    assert 'P3_GUIDED_VELOCITY' in source
    assert 'P2_GUIDED_POSITION' in source


def test_race_p3_release_requires_field_motion_readiness():
    source = (ROOT / 'mission_control/mission_manager_node.py').read_text()
    assert 'self._p3_race_authority_requested()' in source
    assert 'self.p3_readiness_field_ready)' in source
    assert 'self._age(self.last_p3_motion_status_time) <= 0.5' in source
    race = yaml.safe_load(RACE.read_text())
    readiness = race['parkur3_readiness_node']['ros__parameters']
    assert readiness['outdoor_velocity_quality_validated'] is False
    assert readiness['gps_ekf_outdoor_validated'] is False
    assert readiness['estimator_health_contract_validated'] is False
    assert readiness['field_test_runtime_validation'] is True
    adapter = race['parkur3_motion_adapter_node']['ros__parameters']
    assert adapter['max_forward_speed_mps'] == 0.2
    assert adapter['max_yaw_rate_rad_s'] == 0.2


def test_race_boot_disarm_wrong_mode_and_disconnect_cannot_move():
    p2 = dict(
        in_parkur2=False, connected=True, armed=False, mission_valid=True,
        mission_session_valid=True, guided_confirmed=False,
        send_target=True, setpoint_publish=True, operator_override=False,
        emergency=False, target_valid=True, obstacle_fresh=True,
        obstacle_output_fresh=True)
    assert not p2_target_authority(**p2)[0]
    motion = decide_motion(
        enable_motion=True, command_allowed=True, mavros_connected=True,
        vehicle_armed=False, fcu_mode='GUIDED', expected_mode='GUIDED',
        mission_state='BOOT', guidance_state='PARKUR3_SEARCH',
        guidance_age_s=0.01, guidance_timeout_s=0.4,
        guidance_data_fresh=True, proposed_forward=0.5, proposed_yaw=0.2,
        max_forward_speed_mps=0.5, max_yaw_rate_rad_s=0.4)
    assert motion.blocked and (motion.forward, motion.yaw) == (0.0, 0.0)


def test_manager_death_interlocks_and_no_dual_authority_regression():
    bridge = (ROOT.parents[0] /
              'zed_obstacle_map/zed_obstacle_map/obstacle_bridge_node.py')
    bridge_source = bridge.read_text()
    adapter_source = (
        ROOT / 'mission_control/parkur3_motion_adapter_node.py').read_text()
    manager_source = (
        ROOT / 'mission_control/mission_manager_node.py').read_text()
    assert 'not self.mission_state_fresh()' in bridge_source
    assert 'scan.ranges = [self.min_forward] * self.sector_count' in bridge_source
    assert 'mission_state_received_at' in adapter_source
    assert "else ''" in adapter_source
    assert 'self.state == MissionState.STATE_PARKUR2' in manager_source
    assert 'MOTION_STATES' not in manager_source
