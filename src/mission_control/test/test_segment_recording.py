from pathlib import Path

from mission_control.video_recorder_node import (
    P3_RECORD_STATES, recording_windows, unique_session_dir)
from mission_interfaces.msg import MissionState


def test_recording_windows_follow_mission_states():
    assert recording_windows(MissionState.STATE_PARKUR2) == (True, False)
    assert recording_windows(MissionState.STATE_PARKUR3_SEARCH) == (False, True)
    assert recording_windows(MissionState.STATE_DONE_HOLD) == (False, False)
    assert recording_windows(MissionState.STATE_PARKUR3_ABORT) == (False, False)


def test_unique_sessions_never_overwrite(tmp_path):
    first = unique_session_dir(str(tmp_path), '20260817_170000')
    second = unique_session_dir(str(tmp_path), '20260817_170000')
    assert first != second
    assert Path(first).is_dir() and Path(second).is_dir()
