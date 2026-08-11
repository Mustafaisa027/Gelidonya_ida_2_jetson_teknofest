from mission_interfaces.msg import MissionState

from builtin_interfaces.msg import Time

from mission_control.video_recorder_node import (
    grid_stamp_is_new,
    map_recording_window_open,
)


def test_map_recording_closed_outside_parkur2():
    assert not map_recording_window_open(MissionState.STATE_PARKUR1, 4)
    assert not map_recording_window_open(
        MissionState.STATE_PARKUR2_FINISH_DETECTED, 4)
    assert not map_recording_window_open(
        MissionState.STATE_HOLD_OR_SAFE_PAUSE, 4)
    assert not map_recording_window_open(MissionState.STATE_EMERGENCY, 4)


def test_map_recording_requires_wp4_reached():
    assert not map_recording_window_open(MissionState.STATE_PARKUR2, 3)
    assert map_recording_window_open(MissionState.STATE_PARKUR2, 4)


def test_map_recording_closes_at_wp5_even_before_state_update():
    assert not map_recording_window_open(MissionState.STATE_PARKUR2, 5)


def test_reentry_can_open_a_new_segment():
    assert map_recording_window_open(MissionState.STATE_PARKUR2, 4)
    assert not map_recording_window_open(MissionState.STATE_DONE, 5)
    assert map_recording_window_open(MissionState.STATE_PARKUR2, 4)


def test_duplicate_nonzero_grid_stamp_is_not_new():
    stamp = Time(sec=12, nanosec=34)
    is_new, stamp_ns = grid_stamp_is_new(None, stamp)
    assert is_new
    is_new, _ = grid_stamp_is_new(stamp_ns, stamp)
    assert not is_new


def test_zero_grid_stamp_is_accepted_for_sim_publishers():
    is_new, stamp_ns = grid_stamp_is_new(123, Time())
    assert is_new
    assert stamp_ns == 123
