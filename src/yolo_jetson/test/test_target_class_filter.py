from mission_interfaces.msg import TargetColor

from yolo_jetson.zed_yolo_node import (
    TargetSelection,
    ZedHSVNode,
    resolve_target_selection,
    servo8_live_color_valid,
)


class CapturingLogger:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(message)


class SelectionLogSubject:
    def __init__(self):
        self._last_logged_target_selection = None
        self.logger = CapturingLogger()

    def get_logger(self):
        return self.logger


def test_missing_live_color_uses_red_fallback():
    selection = resolve_target_selection(
        TargetColor.UNKNOWN, False, False, False, TargetColor.RED)
    assert selection.source == 'FALLBACK'
    assert selection.color_name == 'red'


def test_required_missing_color_is_fail_closed():
    selection = resolve_target_selection(
        TargetColor.UNKNOWN, False, False, True, TargetColor.RED)
    assert selection.source == 'REQUIRED_MISSING'
    assert selection.color == TargetColor.UNKNOWN


def test_live_green_replaces_fallback():
    selection = resolve_target_selection(
        TargetColor.GREEN, True, True, False, TargetColor.RED)
    assert selection.source == 'LIVE'
    assert selection.color_name == 'green'


def test_valid_servo8_green_status_switches_fallback_to_live_green():
    valid = servo8_live_color_valid(
        TargetColor.GREEN, True, True, TargetColor.GREEN,
        10.0, 50.0, 0.5, 10.1)
    selection = resolve_target_selection(
        TargetColor.GREEN, True, valid, False, TargetColor.RED)
    assert selection.source == 'LIVE'
    assert selection.color_name == 'green'


def test_valid_servo8_black_status_selects_live_black():
    valid = servo8_live_color_valid(
        TargetColor.BLACK, True, True, TargetColor.BLACK,
        10.0, 50.0, 0.5, 10.1)
    selection = resolve_target_selection(
        TargetColor.BLACK, True, valid, False, TargetColor.RED)
    assert selection.source == 'LIVE'
    assert selection.color_name == 'black'


def test_valid_servo8_red_status_selects_live_red():
    valid = servo8_live_color_valid(
        TargetColor.RED, True, True, TargetColor.RED,
        10.0, 50.0, 0.5, 10.1)
    selection = resolve_target_selection(
        TargetColor.RED, True, valid, False, TargetColor.GREEN)
    assert selection.source == 'LIVE'
    assert selection.color_name == 'red'


def test_invalid_live_color_is_deterministic_for_both_policies():
    fallback = resolve_target_selection(
        99, True, False, False, TargetColor.RED)
    required = resolve_target_selection(
        99, True, False, True, TargetColor.RED)
    assert fallback.source == 'LIVE_INVALID_FALLBACK'
    assert fallback.color_name == 'red'
    assert required.source == 'REQUIRED_MISSING'


def test_servo8_status_age_color_and_message_age_are_all_required():
    args = (TargetColor.GREEN, True, True, TargetColor.GREEN)
    assert servo8_live_color_valid(*args, 10.0, 100.0, 0.5, 10.2)
    assert not servo8_live_color_valid(*args, 10.0, 100.0, 0.5, 10.6)
    assert not servo8_live_color_valid(
        TargetColor.GREEN, True, True, TargetColor.RED,
        10.0, 100.0, 0.5, 10.2)
    assert not servo8_live_color_valid(
        TargetColor.GREEN, True, False, TargetColor.GREEN,
        10.0, 100.0, 0.5, 10.2)
    assert not servo8_live_color_valid(
        TargetColor.GREEN, True, True, TargetColor.GREEN,
        10.0, 600.0, 0.5, 10.2)


def test_stale_live_green_falls_back_or_fails_closed():
    fallback = resolve_target_selection(
        TargetColor.GREEN, True, False, False, TargetColor.RED)
    required = resolve_target_selection(
        TargetColor.GREEN, True, False, True, TargetColor.RED)
    assert fallback.source == 'LIVE_STALE_FALLBACK'
    assert fallback.color_name == 'red'
    assert required.source == 'REQUIRED_MISSING'


def test_target_selection_log_is_emitted_only_when_selection_changes():
    subject = SelectionLogSubject()
    fallback = TargetSelection(TargetColor.RED, 'red', 'FALLBACK')
    live_green = TargetSelection(TargetColor.GREEN, 'green', 'LIVE')
    ZedHSVNode._log_target_selection(subject, fallback)
    ZedHSVNode._log_target_selection(subject, fallback)
    ZedHSVNode._log_target_selection(subject, live_green)
    ZedHSVNode._log_target_selection(subject, live_green)
    assert subject.logger.messages == [
        'target_color_source=FALLBACK selected_target_color=red',
        'target_color_source=LIVE selected_target_color=green',
    ]
