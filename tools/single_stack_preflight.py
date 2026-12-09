#!/usr/bin/env python3
"""Read-only canonical ROS stack owner preflight; never changes processes."""

import json
import subprocess
import sys


CANONICAL_NODES = (
    '/mission_manager_node',
    '/pointcloud_filter_node',
    '/obstacle_bridge_node',
    '/parkur3_motion_adapter_node',
)


def run(command):
    result = subprocess.run(
        command, check=False, capture_output=True, text=True, timeout=10)
    return result.returncode, result.stdout.strip(), result.stderr.strip()


def matching_processes(pattern):
    code, output, _error = run(['pgrep', '-af', pattern])
    if code not in (0, 1):
        return []
    return [line for line in output.splitlines() if line.strip()]


def collect():
    _code, active, _error = run([
        'systemctl', 'is-active', 'gelidonya-mission.service'])
    node_code, node_output, node_error = run([
        'ros2', 'node', 'list', '--no-daemon'])
    nodes = node_output.splitlines() if node_code == 0 else []
    counts = {name: nodes.count(name) for name in CANONICAL_NODES}
    launch_processes = matching_processes(
        r'ros2 launch mission_control')
    mavros_processes = matching_processes(r'mavros_node')
    report = {
        'systemd_active': active == 'active',
        'systemd_state': active or 'unknown',
        'ros_graph_error': node_error if node_code else '',
        'launch_processes': launch_processes,
        'mavros_processes': mavros_processes,
        'node_counts': counts,
    }
    report['go'] = bool(
        all(count == 1 for count in counts.values()) and
        len(mavros_processes) == 1 and
        len(launch_processes) == 1)
    return report


def main():
    report = collect()
    print(json.dumps(report, indent=2, sort_keys=True))
    print('GO: exactly one canonical stack owner' if report['go'] else
          'NO-GO: canonical stack ownership is not unique')
    return 0 if report['go'] else 2


if __name__ == '__main__':
    sys.exit(main())
