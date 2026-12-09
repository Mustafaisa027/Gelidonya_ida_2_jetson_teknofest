from types import SimpleNamespace

from mission_interfaces.msg import MissionState

from yolo_jetson.zed_yolo_node import (
    ZedHSVNode, p3_image_compute_required,
)


class Slot:
    def __init__(self):
        self.cleared = 0

    def clear(self):
        self.cleared += 1


class Detector:
    def __init__(self):
        self.resets = 0

    def reset(self):
        self.resets += 1


class Logger:
    def info(self, _message):
        pass


class HsvHarness:
    def __init__(self):
        self.mission_state = MissionState.STATE_BOOT
        self.image_sub = None
        self.image_topic = '/rgb'
        self.image_callback = lambda _msg: None
        self.image_qos = object()
        self.created = 0
        self.destroyed = 0
        self._frame_slot = Slot()
        self.hsv_detector = Detector()

    def create_subscription(self, *_args):
        self.created += 1
        return object()

    def destroy_subscription(self, _sub):
        self.destroyed += 1

    def get_logger(self):
        return Logger()


def state(value):
    return SimpleNamespace(state=value)


def test_hsv_is_off_in_p1_p2_and_has_one_rgb_subscription_in_p3():
    subject = HsvHarness()
    for value in (MissionState.STATE_READY, MissionState.STATE_PARKUR1,
                  MissionState.STATE_PARKUR2):
        ZedHSVNode.mission_state_callback(subject, state(value))
        assert subject.image_sub is None

    for value in (MissionState.STATE_PARKUR3_PRECHECK,
                  MissionState.STATE_PARKUR3_SEARCH,
                  MissionState.STATE_PARKUR3_ATTACK):
        ZedHSVNode.mission_state_callback(subject, state(value))
        assert subject.image_sub is not None
    assert subject.created == 1

    ZedHSVNode.mission_state_callback(
        subject, state(MissionState.STATE_DONE_HOLD))
    assert subject.image_sub is None
    assert subject.destroyed == 1
    assert subject._frame_slot.cleared == 1


def test_hsv_compute_state_contract():
    assert not p3_image_compute_required(MissionState.STATE_PARKUR1)
    assert not p3_image_compute_required(MissionState.STATE_PARKUR2)
    assert p3_image_compute_required(MissionState.STATE_PARKUR3_PRECHECK)
    assert p3_image_compute_required(MissionState.STATE_PARKUR3_SEARCH)

