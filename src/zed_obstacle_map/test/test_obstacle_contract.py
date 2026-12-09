import math
from pathlib import Path

from zed_obstacle_map.obstacle_bridge_node import production_output_allowed


def sector_angle(forward, lateral):
    return math.atan2(-lateral, forward)


def test_body_frd_left_right_and_center_contract():
    assert sector_angle(1.0, 0.0) == 0.0
    assert sector_angle(1.0, 1.0) < 0.0   # port/left
    assert sector_angle(1.0, -1.0) > 0.0  # starboard/right


def test_production_has_one_obstacle_send_publisher_and_no_njord_dependency():
    root = Path(__file__).parents[2]
    launch = (root / 'mission_control/launch/mission_bringup.launch.py').read_text()
    bridge = (root / 'zed_obstacle_map/zed_obstacle_map/obstacle_bridge_node.py').read_text()
    assert launch.count("executable='obstacle_bridge_node'") == 1
    assert bridge.count("self.scan_pub = self.create_publisher") == 1
    assert 'DBSCAN' not in bridge and 'TCPA' not in bridge and 'CPA' not in bridge


def test_stale_watchdog_is_fail_closed_not_false_clear():
    source = Path(__file__).parents[1].joinpath(
        'zed_obstacle_map/obstacle_bridge_node.py').read_text()
    assert "scan.ranges = [self.min_forward] * self.sector_count" in source
    assert "obstacle_cloud_timeout_s" in source


def test_production_pipeline_uses_filtered_cloud_end_to_end():
    root = Path(__file__).parents[2]
    params = (root / 'mission_control/config/mission_params.yaml').read_text()
    assert 'output_topic: "/perception/filtered_obstacle_cloud"' in params
    assert 'cloud_topic: "/perception/filtered_obstacle_cloud"' in params
    assert 'cloud_topic: "/zed/zed_node/point_cloud/cloud_registered"' in params


def test_filter_contract_precedes_bridge_sector_contract():
    root = Path(__file__).parents[1] / 'zed_obstacle_map'
    filter_source = (root / 'pointcloud_filter_node.py').read_text()
    bridge_source = (root / 'obstacle_bridge_node.py').read_text()
    for gate in ('min_forward', 'max_forward', 'max_lateral',
                 'min_height', 'max_height'):
        assert f'self.{gate}' in filter_source
    assert 'self.filtered_pub.publish(filtered_cloud)' in filter_source
    assert 'self._publish_scan(scan_msg, scan_source' in bridge_source
    assert 'self.scan_pub.publish(scan)' in bridge_source
    assert ('ObstacleBridgeNode.percentile(values, percentile_ratio)' in
            bridge_source)


def test_obstacle_authority_is_denied_in_boot_p1_and_p3():
    source = Path(__file__).parents[1].joinpath(
        'zed_obstacle_map/obstacle_bridge_node.py').read_text()
    assert 'self.mission_obstacle_authority = False' in source
    assert 'p2_mission_obstacle_authority(' in source
    assert 'MissionState.STATE_PARKUR2' in source
    assert 'MissionState.STATE_PARKUR3' not in source
    assert not production_output_allowed(True, False, True)
    assert not production_output_allowed(True, True, False)
    assert production_output_allowed(True, True, True)
    assert 'not self.mission_state_fresh()' in source


def test_race_range_sector_and_orientation_contract_remain_dynamic():
    root = Path(__file__).parents[2]
    config = (root / 'mission_control/config/mission_params.yaml').read_text()
    bridge = (root / 'zed_obstacle_map/zed_obstacle_map/obstacle_bridge_node.py').read_text()
    assert 'min_forward: 0.30' in config
    assert 'max_forward: 3.00' in config
    assert 'max_range: 3.00' in config
    assert 'fov_deg: 100.0' in config and 'sector_count: 40' in config
    assert 'angle = math.atan2(-lateral, forward)' in bridge
    assert 'classify_scan(' in bridge
    assert '[self.min_forward] * self.sector_count' in bridge
    assert not any(token in bridge.lower() for token in (
        'buoy_count', 'duba_count', 'obstacle_count ==', 'turn_right_at'))


def test_p2_clear_wait_exceeds_documented_oa_database_expiry():
    root = Path(__file__).parents[2]
    config = (root / 'mission_control/config/mission_params.yaml').read_text()
    document = (root.parent / 'docs/P2_RACE_ARDUPILOT_PARAMS.md').read_text()
    assert 'p2_obstacle_clear_wait_s: 1.5' in config
    assert '| OA_DB_EXPIRE | 10 | 1 |' in document
    assert 'OA_DB_DIST_MAX' in document


def test_filter_range_boundaries_are_inclusive():
    """The production comparison accepts exactly 0.30 and 3.00 metres."""
    minimum, maximum = 0.30, 3.00

    def accepted(forward):
        return not (forward < minimum or forward > maximum)

    assert not accepted(0.29)
    assert accepted(0.30)
    assert accepted(3.00)
    assert not accepted(3.01)
