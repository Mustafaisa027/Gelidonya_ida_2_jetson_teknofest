from pathlib import Path
import importlib.util
import subprocess

import yaml

from mission_control.video_recorder_node import Mp4Worker


ROOT = Path(__file__).parents[1]
WS = ROOT.parents[1]


def test_obstacle_map_launch_is_independent_and_unique_in_all_profiles():
    mission = (ROOT / 'launch/mission_bringup.launch.py').read_text()
    dryrun = (ROOT / 'launch/system_bringup_dryrun.launch.py').read_text()
    race = (ROOT / 'launch/system_bringup_race_authorized.launch.py').read_text()
    assert mission.count("executable='obstacle_map_node'") == 1
    assert "LaunchConfiguration('use_obstacle_map')" in mission
    assert "'use_obstacle_map': 'true'" in dryrun
    assert "'use_recording': 'false'" in dryrun
    assert "'use_obstacle_map': 'true'" in race


def test_debug_set_parkur_service_is_closed_except_explicit_test_launch():
    for name in ('mission_params.yaml', 'mission_params_dryrun.yaml',
                 'mission_params_race_authorized.yaml'):
        config = yaml.safe_load((ROOT / 'config' / name).read_text())
        manager = config['mission_manager_node']['ros__parameters']
        assert manager['enable_debug_set_parkur_service'] is False
    test_launch = (ROOT / 'launch/test_parkur.launch.py').read_text()
    assert "'enable_debug_set_parkur_service': True" in test_launch
    source = (ROOT / 'mission_control/mission_manager_node.py').read_text()
    assert 'if self.enable_debug_set_parkur_service:' in source


class Logger:
    def __init__(self):
        self.errors = []

    def error(self, message):
        self.errors.append(message)


class FakeProcess:
    def __init__(self, wait_results):
        self.wait_results = list(wait_results)
        self.terminate_calls = 0
        self.kill_calls = 0
        self.wait_calls = 0

    def terminate(self):
        self.terminate_calls += 1

    def kill(self):
        self.kill_calls += 1

    def wait(self, timeout):
        self.wait_calls += 1
        result = self.wait_results.pop(0)
        if result == 'timeout':
            raise subprocess.TimeoutExpired('ffmpeg', timeout)
        return result


def worker_with(process):
    worker = object.__new__(Mp4Worker)
    worker.process = process
    worker.logger = Logger()
    return worker


def test_ffmpeg_terminate_succeeds_and_is_reaped():
    process = FakeProcess([0])
    assert worker_with(process)._terminate_and_reap()
    assert (process.terminate_calls, process.kill_calls, process.wait_calls) == (
        1, 0, 1)


def test_ffmpeg_terminate_timeout_escalates_to_kill_and_reap():
    process = FakeProcess(['timeout', 0])
    assert worker_with(process)._terminate_and_reap()
    assert (process.terminate_calls, process.kill_calls, process.wait_calls) == (
        1, 1, 2)


def test_ffmpeg_kill_timeout_is_bounded_and_diagnostic():
    process = FakeProcess(['timeout', 'timeout'])
    worker = worker_with(process)
    assert not worker._terminate_and_reap(0.01, 0.01)
    assert process.wait_calls == 2
    assert worker.logger.errors


def test_single_stack_preflight_is_read_only_and_counts_owners(monkeypatch):
    path = WS / 'tools/single_stack_preflight.py'
    spec = importlib.util.spec_from_file_location('stack_preflight', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    calls = []

    def fake_run(command):
        calls.append(command)
        if command[:2] == ['systemctl', 'is-active']:
            return 0, 'active', ''
        if command[:3] == ['ros2', 'node', 'list']:
            return 0, '\n'.join(module.CANONICAL_NODES), ''
        return 1, '', ''

    monkeypatch.setattr(module, 'run', fake_run)
    monkeypatch.setattr(
        module, 'matching_processes', lambda pattern: ['1 process'])
    report = module.collect()
    assert report['go']
    assert all(command[0] in ('systemctl', 'ros2') for command in calls)

