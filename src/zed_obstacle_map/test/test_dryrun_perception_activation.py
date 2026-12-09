from pathlib import Path
from types import SimpleNamespace
import math

import yaml
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Header

from mission_interfaces.msg import MissionState
from zed_obstacle_map.obstacle_bridge_node import (
    ObstacleBridgeNode, classify_scan, dryrun_mavros_forward_allowed,
    filtered_cloud_structure_valid, frame_matches_coordinate_mode,
    p2_mission_obstacle_authority, production_output_allowed)
from zed_obstacle_map.obstacle_map_node import ZedObstacleMapNode
from zed_obstacle_map.pointcloud_filter_node import (
    PointCloudFilterNode, source_structure_valid)


ROOT = Path(__file__).parents[2]
DRYRUN = ROOT / 'mission_control/config/mission_params_dryrun.yaml'
NORMAL = ROOT / 'mission_control/config/mission_params.yaml'
RACE = ROOT / 'mission_control/config/mission_params_race_authorized.yaml'


class Logger:
    def info(self, _message):
        pass


class FilterHarness:
    def __init__(self, force=False):
        self.dry_run_force_active = force
        self.parkur2_active = False
        self.cloud_sub = None
        self.cloud_topic = '/raw'
        self.cloud_callback = lambda _msg: None
        self.created = 0
        self.destroyed = 0

    def create_subscription(self, *_args):
        self.created += 1
        return object()

    def destroy_subscription(self, _sub):
        self.destroyed += 1

    def get_logger(self):
        return Logger()


def state(value):
    return SimpleNamespace(state=value)


def apply(subject, value):
    PointCloudFilterNode.mission_state_callback(subject, state(value))


def test_default_ready_off_parkur2_on_and_p3_destroys_subscription():
    subject = FilterHarness()
    apply(subject, MissionState.STATE_READY)
    assert subject.cloud_sub is None and subject.created == 0
    apply(subject, MissionState.STATE_PARKUR2)
    assert subject.cloud_sub is not None and subject.created == 1
    apply(subject, MissionState.STATE_PARKUR3)
    assert subject.cloud_sub is None and subject.destroyed == 1


def test_dryrun_force_keeps_one_subscription_across_non_p2_states():
    subject = FilterHarness(force=True)
    for value in (MissionState.STATE_READY, MissionState.STATE_BOOT,
                  MissionState.STATE_PARKUR1, MissionState.STATE_PARKUR3):
        apply(subject, value)
        assert subject.cloud_sub is not None
    assert subject.created == 1
    assert subject.destroyed == 0


def load(path):
    return yaml.safe_load(path.read_text())


def test_only_dryrun_profile_forces_the_perception_chain():
    dryrun, normal, race = load(DRYRUN), load(NORMAL), load(RACE)
    nodes = ('pointcloud_filter_node', 'obstacle_map_node',
             'obstacle_bridge_node')
    for node in nodes:
        assert dryrun[node]['ros__parameters']['dry_run_force_active'] is True
        assert normal[node]['ros__parameters'].get(
            'dry_run_force_active', False) is False
        assert race[node]['ros__parameters'].get(
            'dry_run_force_active', False) is False
    dry_bridge = dryrun['obstacle_bridge_node']['ros__parameters']
    assert dry_bridge['dry_run_forward_to_mavros'] is False
    for config in (normal, race):
        assert config['obstacle_bridge_node']['ros__parameters'].get(
            'dry_run_forward_to_mavros', False) is False


def test_all_profiles_use_field_validated_obstacle_cloud_timeout():
    for path in (NORMAL, DRYRUN, RACE):
        config = load(path)
        timeout = config['obstacle_bridge_node']['ros__parameters'][
            'obstacle_cloud_timeout_s']
        assert timeout == 1.50


def test_dryrun_motion_and_runtime_authorities_remain_closed():
    config = load(DRYRUN)
    manager = config['mission_manager_node']['ros__parameters']
    adapter = config['parkur3_motion_adapter_node']['ros__parameters']
    readiness = config['parkur3_readiness_node']['ros__parameters']
    assert manager['manage_flight_mode'] is False
    assert manager['enable_setpoint_publish'] is False
    assert manager['p2_send_guided_target'] is False
    assert adapter['enable_motion'] is False
    assert adapter['command_allowed'] is False
    assert readiness['field_test_runtime_validation'] is False


def test_filter_boundaries_and_empty_cloud_contract():
    subject = SimpleNamespace(
        min_forward=0.30, max_forward=3.00, max_lateral=4.00,
        min_height=0.05, max_height=1.20)

    def accepted(distance):
        return PointCloudFilterNode.pass_filter(
            subject, distance, 0.0, 0.5)
    assert not accepted(0.29)
    assert accepted(0.30)
    assert accepted(3.00)
    assert not accepted(3.01)

    cloud = PointCloudFilterNode.create_xyz_cloud(None, Header(), [])
    assert cloud.width == 0
    assert cloud.row_step == 0
    assert bytes(cloud.data) == b''

    raw = PointCloud2()
    raw.width, raw.height, raw.point_step, raw.row_step = 1, 1, 12, 12
    raw.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)]
    raw.data = bytes(12)
    assert source_structure_valid(raw)
    raw.width = 0
    assert not source_structure_valid(raw)
    assert frame_matches_coordinate_mode('zed_left_camera_frame', 'ros')
    assert not frame_matches_coordinate_mode(
        'zed_left_camera_optical_frame', 'ros')
    assert frame_matches_coordinate_mode(
        'zed_left_camera_optical_frame', 'optical')


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class Now:
    nanoseconds = 1_000_000_000

    def to_msg(self):
        from builtin_interfaces.msg import Time
        return Time(sec=1)


class Clock:
    def now(self):
        return Now()


class WatchdogDuration:
    def __init__(self, seconds):
        self.nanoseconds = int(seconds * 1_000_000_000)


class WatchdogTime:
    def __init__(self, seconds):
        self.seconds = float(seconds)
        self.nanoseconds = int(seconds * 1_000_000_000)

    def __sub__(self, other):
        return WatchdogDuration(self.seconds - other.seconds)

    def to_msg(self):
        from builtin_interfaces.msg import Time
        return Time(
            sec=int(self.seconds),
            nanosec=int((self.seconds % 1.0) * 1_000_000_000))


class WatchdogHarness:
    def __init__(self, age_s):
        self.cloud_timeout = 1.50
        self.dry_run_force_active = True
        self.last_cloud_time = WatchdogTime(10.0 - age_s)
        self.filter_join = SimpleNamespace(expire=lambda _now: [])
        self.frame_id = 'task2_mavlink_body_frd'
        self.sector_width = math.radians(2.5)
        self.angle_min_edge = math.radians(-50.0)
        self.sector_count = 40
        self.min_forward = 0.30
        self.max_range = 3.00
        self.stale_blocking = False
        self.published = []

    def authority_active(self):
        return True

    def get_clock(self):
        return SimpleNamespace(now=lambda: WatchdogTime(10.0))

    def get_parameter(self, _name):
        return SimpleNamespace(value=10.0)

    def _publish_scan(self, scan, source):
        self.published.append((scan, source))

    def get_logger(self):
        return SimpleNamespace(error=lambda _message: None)


def test_watchdog_boundary_preserves_fresh_then_fails_closed_when_stale():
    fresh = WatchdogHarness(age_s=1.49)
    ObstacleBridgeNode.watchdog_callback(fresh)
    assert fresh.published == []
    assert fresh.stale_blocking is False

    stale = WatchdogHarness(age_s=1.51)
    ObstacleBridgeNode.watchdog_callback(stale)
    assert len(stale.published) == 1
    scan, source = stale.published[0]
    assert source == 'STALE_FAIL_CLOSED'
    assert len(scan.ranges) == 40
    assert all(
        math.isclose(value, 0.30, abs_tol=1e-6) for value in scan.ranges)
    assert stale.stale_blocking is True


class MapHarness:
    def __init__(self, force):
        self.dry_run_force_active = force
        self.parkur2_active = False
        self.sub = None
        self.cloud_topic = '/filtered'
        self.cloud_callback = lambda _msg: None
        self.created = 0
        self.destroyed = 0

    def create_subscription(self, *_args):
        self.created += 1
        return object()

    def destroy_subscription(self, _sub):
        self.destroyed += 1

    def get_logger(self):
        return Logger()


def test_map_dryrun_lifecycle_stays_active_without_duplicates():
    subject = MapHarness(True)
    for value in (MissionState.STATE_READY, MissionState.STATE_BOOT,
                  MissionState.STATE_PARKUR1, MissionState.STATE_PARKUR3):
        ZedObstacleMapNode.mission_state_callback(subject, state(value))
        assert subject.sub is not None
    assert subject.created == 1 and subject.destroyed == 0


def test_fresh_clear_real_invalid_and_stale_scan_contracts():
    sectors = [[] for _ in range(40)]
    source, ranges = classify_scan(True, 0, sectors, 0.30, 0.10)
    assert source == 'CLEAR' and all(math.isinf(value) for value in ranges)

    sectors[20] = [1.2, 1.0]
    source, ranges = classify_scan(True, 2, sectors, 0.30, 0.10)
    assert source == 'REAL' and math.isclose(ranges[20], 1.0)

    source, ranges = classify_scan(False, 0, sectors, 0.30, 0.10)
    assert source == 'INVALID_FAIL_CLOSED'
    assert all(math.isclose(value, 0.30) for value in ranges)

    header = Header()
    header.frame_id = 'zed_left_camera_frame'
    empty = PointCloudFilterNode.create_xyz_cloud(None, header, [])
    assert filtered_cloud_structure_valid(empty)
    source, ranges = classify_scan(True, empty.width, sectors, 0.30, 0.10)
    assert source == 'CLEAR'
    assert len(ranges) == 40 and all(math.isinf(value) for value in ranges)

    bridge_source = (ROOT / 'zed_obstacle_map/zed_obstacle_map/'
                     'obstacle_bridge_node.py').read_text()
    assert "[self.min_forward] * self.sector_count" in bridge_source
    assert "self._publish_scan(scan, 'STALE_FAIL_CLOSED')" in bridge_source


def test_production_and_dryrun_mavros_authority_gates():
    assert not production_output_allowed(True, False, True)  # BOOT/P1/P3
    assert production_output_allowed(True, True, True)       # real P2
    assert not dryrun_mavros_forward_allowed(
        True, False, True, True, False, 'HOLD')
    assert dryrun_mavros_forward_allowed(
        True, True, True, True, False, 'HOLD')
    assert not dryrun_mavros_forward_allowed(
        True, True, True, True, True, 'HOLD')       # armed
    assert not dryrun_mavros_forward_allowed(
        True, True, False, True, False, 'HOLD')     # stale MAVROS
    assert not dryrun_mavros_forward_allowed(
        True, True, True, True, False, 'AUTO')      # driving mode


def test_p2_production_sensor_forwarding_does_not_depend_on_actual_mode():
    # production_output_allowed intentionally has no mode argument.  P2 sensor
    # transport is identical while the FCU is still AUTO or already GUIDED.
    for _actual_mode in ('AUTO', 'GUIDED'):
        assert production_output_allowed(
            True, True, True, True, True, False)
    # P1 and P3 both present mission_authority=False.
    for _state in (MissionState.STATE_PARKUR1, MissionState.STATE_PARKUR3):
        assert not production_output_allowed(
            True, False, True, True, True, False)
    assert not production_output_allowed(
        True, True, True, True, False, False)
    assert not production_output_allowed(
        True, True, True, True, True, True)


def test_p2_sensor_stays_on_until_actual_hold_then_turns_off():
    assert p2_mission_obstacle_authority(
        MissionState.STATE_PARKUR2, 'AUTO', False)
    assert p2_mission_obstacle_authority(
        MissionState.STATE_PARKUR2, 'GUIDED', False)
    assert p2_mission_obstacle_authority(
        MissionState.STATE_PARKUR2_FINISH_DETECTED, 'GUIDED', False)
    assert p2_mission_obstacle_authority(
        MissionState.STATE_HOLD_OR_SAFE_PAUSE, 'GUIDED', False)
    assert not p2_mission_obstacle_authority(
        MissionState.STATE_HOLD_OR_SAFE_PAUSE, 'HOLD', False)
    assert not p2_mission_obstacle_authority(
        MissionState.STATE_PARKUR1, 'AUTO', False)
    assert not p2_mission_obstacle_authority(
        MissionState.STATE_PARKUR3_PRECHECK, 'HOLD', False)
    assert not p2_mission_obstacle_authority(
        MissionState.STATE_PARKUR2, 'AUTO', True)


def test_historical_like_obstacle_points_produce_finite_sector_ranges():
    sectors = [[] for _ in range(40)]
    sectors[12] = [0.70, 0.66, 0.90]
    sectors[20] = [0.37, 0.42]
    source, ranges = classify_scan(True, 5, sectors, 0.30, 0.10)
    assert source == 'REAL'
    assert math.isclose(ranges[12], 0.66)
    assert math.isclose(ranges[20], 0.37)
    assert sum(math.isfinite(value) for value in ranges) == 2


def test_perception_only_routes_diagnostic_but_not_mavros():
    diagnostic, mavros = Publisher(), Publisher()
    subject = SimpleNamespace(
        dry_run_force_active=True, dryrun_scan_pub=diagnostic,
        scan_pub=mavros, last_scan_source='', forwarded_count=0,
        scan_topic='/mavros/obstacle/send',
        get_logger=lambda: SimpleNamespace(info=lambda *_a, **_k: None),
        mavros_forward_allowed=lambda: False,
        _publish_status=lambda *_args: None)
    ObstacleBridgeNode._publish_scan(
        subject, LaserScan(), 'CLEAR', True, None)
    assert len(diagnostic.messages) == 1
    assert mavros.messages == []

    subject.mavros_forward_allowed = lambda: True
    ObstacleBridgeNode._publish_scan(
        subject, LaserScan(), 'REAL', True, None)
    assert len(diagnostic.messages) == 2
    assert len(mavros.messages) == 1


def test_diagnostic_status_exposes_required_health_contract():
    source = (ROOT / 'zed_obstacle_map/zed_obstacle_map/'
              'obstacle_bridge_node.py').read_text()
    for field in (
            'dry_run_force_active', 'dry_run_forward_to_mavros',
            'mavros_forward_allowed', 'upstream_cloud_fresh',
            'source_frame_valid', 'filtered_cloud_fresh',
            'input_point_count', 'roi_point_count', 'output_point_count',
            'scan_source'):
        assert repr(field) in source


def test_requested_filter_and_bridge_geometry_defaults_are_unchanged():
    filter_source = (ROOT / 'zed_obstacle_map/zed_obstacle_map/'
                     'pointcloud_filter_node.py').read_text()
    for declaration in (
            "'min_forward', 0.30", "'max_forward', 3.00",
            "'max_lateral', 4.00", "'min_height', -0.35",
            "'max_height', 0.40", "'point_stride', 2",
            "'voxel_size', 0.05", "'max_output_points', 20000"):
        assert declaration in filter_source
    bridge = load(DRYRUN)['obstacle_bridge_node']['ros__parameters']
    assert bridge['fov_deg'] == 100.0
    assert bridge['sector_count'] == 40
    assert bridge['min_forward'] == 0.30
    assert bridge['max_range'] == 3.00


def test_bridge_height_band_never_narrower_than_filter_band():
    """Bridge ikinci kesiti filtre bandini daraltirsa duba noktalari yok olur."""
    for profile in (NORMAL, DRYRUN, RACE):
        params = load(profile)
        filter_band = params['pointcloud_filter_node']['ros__parameters']
        bridge_band = params['obstacle_bridge_node']['ros__parameters']
        assert bridge_band['min_height'] <= filter_band['min_height']
        assert bridge_band['max_height'] >= filter_band['max_height']
        # Su hattinin ustunde kalan bir band dubayi goremez (saha: ROI:0).
        assert filter_band['min_height'] < 0.0
