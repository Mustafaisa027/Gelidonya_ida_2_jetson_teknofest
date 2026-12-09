from collections import deque
from types import SimpleNamespace

from mission_interfaces.msg import MissionState

from mission_control.mission_manager_node import (
    MissionManagerNode, p3_precheck_sensor_required,
)
from mission_control.parkur3_guidance_node import (
    Parkur3GuidanceNode, p3_guidance_compute_required,
)


class SensorHarness:
    def __init__(self):
        self.camera_info_sub = None
        self.depth_sub = None
        self.depth_qos = object()
        self.depth_image = object()
        self.depth_message = object()
        self.depth_time = object()
        self.depth_frames = deque([object()])
        self.created = 0
        self.destroyed = 0
        self.reset_count = 0

    def _param(self, name):
        return {'camera_info_topic': '/info', 'depth_topic': '/depth'}[name]

    def create_subscription(self, *_args):
        self.created += 1
        return object()

    def destroy_subscription(self, _sub):
        self.destroyed += 1

    def on_camera_info(self, _msg):
        pass

    def on_depth(self, _msg):
        pass

    def _reset_depth_tracking(self):
        self.reset_count += 1


def test_guidance_depth_lifecycle_is_idempotent():
    subject = SensorHarness()
    Parkur3GuidanceNode._set_sensor_subscriptions(subject, False)
    assert subject.created == 0

    Parkur3GuidanceNode._set_sensor_subscriptions(subject, True)
    Parkur3GuidanceNode._set_sensor_subscriptions(subject, True)
    assert subject.created == 2  # one CameraInfo plus one depth Image

    Parkur3GuidanceNode._set_sensor_subscriptions(subject, False)
    Parkur3GuidanceNode._set_sensor_subscriptions(subject, False)
    assert subject.destroyed == 2
    assert subject.depth_sub is None
    assert subject.camera_info_sub is None


def test_guidance_compute_contract_is_p3_only_with_explicit_sim_exception():
    assert not p3_guidance_compute_required(MissionState.STATE_PARKUR1)
    assert not p3_guidance_compute_required(MissionState.STATE_PARKUR2)
    assert p3_guidance_compute_required(MissionState.STATE_PARKUR3_PRECHECK)
    assert p3_guidance_compute_required(MissionState.STATE_PARKUR3_ATTACK)
    assert p3_guidance_compute_required(MissionState.STATE_READY, True)


class ManagerSensorHarness:
    def __init__(self):
        self.zed_image_sub = None
        self.camera_info_sub = None
        self.cb_sensors = object()
        self.last_zed_time = object()
        self.last_camera_info_time = object()
        self.created = 0
        self.destroyed = 0

    def create_subscription(self, *_args, **_kwargs):
        self.created += 1
        return object()

    def destroy_subscription(self, _sub):
        self.destroyed += 1

    def on_zed_image(self, _msg):
        pass

    def on_camera_info(self, _msg):
        pass


def test_manager_precheck_image_lifecycle_is_p3_only_and_idempotent():
    subject = ManagerSensorHarness()
    MissionManagerNode._set_p3_precheck_subscriptions(subject, False)
    assert subject.created == 0
    MissionManagerNode._set_p3_precheck_subscriptions(subject, True)
    MissionManagerNode._set_p3_precheck_subscriptions(subject, True)
    assert subject.created == 2
    MissionManagerNode._set_p3_precheck_subscriptions(subject, False)
    assert subject.destroyed == 2
    assert subject.zed_image_sub is None
    assert subject.camera_info_sub is None

    assert not p3_precheck_sensor_required(MissionState.STATE_PARKUR1)
    assert not p3_precheck_sensor_required(MissionState.STATE_PARKUR2)
    assert p3_precheck_sensor_required(MissionState.STATE_PARKUR3_PRECHECK)

