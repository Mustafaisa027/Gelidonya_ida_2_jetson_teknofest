"""Static contract tests for the single TEKNOFEST production boot tree."""

from pathlib import Path

import yaml


ROOT = Path(__file__).parents[1]
WS = ROOT.parents[1]


def text(path):
    return path.read_text(encoding='utf-8')


def test_production_and_dryrun_have_one_shared_topology():
    system = text(ROOT / 'launch/system_bringup.launch.py')
    dryrun = text(ROOT / 'launch/system_bringup_dryrun.launch.py')
    assert system.count("'launch', 'mission_bringup.launch.py'") == 1
    assert dryrun.count("'system_bringup.launch.py'") == 1
    assert 'mission_params_dryrun.yaml' in dryrun
    assert 'mission_params_dryrun.yaml' not in system


def test_production_tree_contains_every_required_internal_node():
    mission = text(ROOT / 'launch/mission_bringup.launch.py')
    required = (
        'mission_manager_node', 'servo8_color_receiver_node',
        'parkur3_guidance_node', 'parkur3_motion_adapter_node',
        'parkur3_fcu_feedback_node', 'parkur3_readiness_node',
        'ardurover_ekf_adapter_node',
        'pointcloud_filter_node', 'obstacle_bridge_node', 'zed_hsv_node',
        'video_recorder_node', 'obstacle_map_node')
    for executable in required:
        assert mission.count(f"executable='{executable}'") == 1


def test_mavros_and_zed_have_exactly_one_production_owner():
    launch_dir = ROOT / 'launch'
    system = text(launch_dir / 'system_bringup.launch.py')
    mission = text(launch_dir / 'mission_bringup.launch.py')
    assert system.count("executable='mavros_node'") == 1
    assert system.count("'zed_camera.launch.py'") == 1
    assert 'mavros_node' not in mission
    assert 'zed_camera.launch.py' not in mission


def test_production_runtime_has_no_old_workspace_reference():
    runtime_files = (
        ROOT / 'launch/system_bringup.launch.py',
        ROOT / 'launch/mission_bringup.launch.py',
        ROOT / 'config/mission_params.yaml',
        WS / 'deploy/gelidonya-mission.service')
    forbidden = (
        '/collision_avoidance', '/task2/', 'njord', 'task2_competition',
        'system_bringup_dryrun.launch.py')
    joined = '\n'.join(text(path).lower() for path in runtime_files)
    assert not any(item in joined for item in forbidden)


def test_boot_service_is_one_production_launch_owner():
    service = text(WS / 'deploy/gelidonya-mission.service')
    assert 'WorkingDirectory=/home/gelidonya_2/obstacle_map_ws' in service
    assert service.count('system_bringup.launch.py') == 1
    assert 'system_bringup_dryrun.launch.py' not in service
    assert '/collision_avoidance' not in service
    assert '/home/gelidonya_2/task2' not in service
    assert 'Restart=on-failure' in service
    assert 'KillMode=mixed' in service


def test_production_boot_safety_gates_remain_closed():
    config = yaml.safe_load(text(ROOT / 'config/mission_params.yaml'))
    manager = config['mission_manager_node']['ros__parameters']
    adapter = config['parkur3_motion_adapter_node']['ros__parameters']
    assert manager['manage_flight_mode'] is False
    assert manager['enable_motion'] is False
    assert manager['enable_setpoint_publish'] is False
    assert manager['p2_send_guided_target'] is False
    assert adapter['enable_motion'] is False
    assert adapter['command_allowed'] is False
