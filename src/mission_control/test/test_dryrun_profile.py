"""Static and pure-gate proofs for the dedicated safe dry-run profile."""

import copy
from pathlib import Path

import yaml

from mission_control.mission_manager_node import (
    mode_request_allowed, p2_setpoint_allowed)
from mission_control.parkur3_motion_policy import decide_motion


ROOT = Path(__file__).parents[1]
CONFIG = ROOT / 'config/mission_params_dryrun.yaml'
PRODUCTION = ROOT / 'config/mission_params.yaml'
LAUNCH = ROOT / 'launch/system_bringup_dryrun.launch.py'


def section(text, name, next_name=None):
    value = text.split(name + ':', 1)[1]
    return value.split(next_name + ':', 1)[0] if next_name else value


def test_dryrun_config_exists_and_manager_gates_are_closed():
    assert CONFIG.is_file()
    manager = section(CONFIG.read_text(), 'mission_manager_node',
                      'iha_color_receiver_node')
    for setting in (
            'manage_flight_mode: false', 'enable_motion: false',
            'enable_setpoint_publish: false',
            'p2_send_guided_target: false'):
        assert setting in manager


def test_dryrun_adapter_gates_are_closed():
    adapter = section(CONFIG.read_text(), 'parkur3_motion_adapter_node',
                      'kamikaze_node')
    assert 'enable_motion: false' in adapter
    assert 'command_allowed: false' in adapter
    assert 'expected_fcu_mode: "GUIDED"' in adapter


def test_dryrun_differs_only_by_perception_force_active_overrides():
    dryrun = yaml.safe_load(CONFIG.read_text())
    production = yaml.safe_load(PRODUCTION.read_text())
    normalized = copy.deepcopy(dryrun)
    for node in ('pointcloud_filter_node', 'obstacle_map_node',
                 'obstacle_bridge_node'):
        assert normalized[node]['ros__parameters'].pop(
            'dry_run_force_active') is True
    bridge = normalized['obstacle_bridge_node']['ros__parameters']
    assert bridge.pop('dry_run_forward_to_mavros') is False
    assert bridge.pop('dry_run_scan_topic') == '/dryrun/obstacle_scan'
    assert bridge.pop('dry_run_status_topic') == '/dryrun/obstacle_status'
    assert normalized == production


def test_dryrun_wrapper_reuses_system_and_locks_safe_profile():
    launch = LAUNCH.read_text()
    assert 'system_bringup.launch.py' in launch
    assert 'mission_params_dryrun.yaml' in launch
    assert "'use_recording': 'false'" in launch
    assert "'use_hsv': 'true'" in launch
    assert "'use_avoidance': 'true'" in launch
    assert 'kamikaze_node' not in launch
    assert 'enable_motion' not in launch
    assert 'command_allowed' not in launch


def test_manage_flight_mode_false_blocks_mode_request():
    assert not mode_request_allowed(False, 'GUIDED', False)
    assert mode_request_allowed(True, 'GUIDED', False)


def test_each_p2_setpoint_gate_independently_blocks():
    assert not p2_setpoint_allowed(False, True)
    assert not p2_setpoint_allowed(True, False)
    assert not p2_setpoint_allowed(False, False)
    assert p2_setpoint_allowed(True, True)


def test_dryrun_adapter_cannot_emit_nonzero():
    base = dict(
        mavros_connected=True, vehicle_armed=True,
        fcu_mode='GUIDED', expected_mode='GUIDED',
        mission_state='PARKUR3_ATTACK', guidance_state='PARKUR3_ATTACK',
        guidance_age_s=0.01, guidance_timeout_s=0.40,
        guidance_data_fresh=True, proposed_forward=0.5, proposed_yaw=0.4,
        max_forward_speed_mps=0.5, max_yaw_rate_rad_s=0.4)
    for enable, allowed in ((False, False), (False, True), (True, False)):
        result = decide_motion(
            enable_motion=enable, command_allowed=allowed, **base)
        assert result.blocked
        assert (result.forward, result.yaw) == (0.0, 0.0)


def test_dryrun_production_topology_has_no_forbidden_authority():
    mission_launch = (ROOT / 'launch/mission_bringup.launch.py').read_text()
    adapter = (ROOT / 'mission_control/parkur3_motion_adapter_node.py').read_text()
    assert "executable='kamikaze_node'" not in mission_launch
    forbidden = ("'/mavros/cmd/arming'", "'/mavros/rc/override'",
                 'OverrideRCIn(', 'CommandLong(', 'SetMode(')
    assert all(token not in adapter for token in forbidden)


def test_manager_source_requires_both_p2_gates():
    source = (ROOT / 'mission_control/mission_manager_node.py').read_text()
    assert 'p2_setpoint_allowed(' in source
    assert 'self.p2_send_target, self.enable_setpoint_publish' in source
