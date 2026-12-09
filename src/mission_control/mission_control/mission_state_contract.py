"""Canonical symbolic names for the MissionState wire enum."""

from mission_interfaces.msg import MissionState


MISSION_STATE_NAMES = {
    MissionState.STATE_BOOT: 'BOOT',
    MissionState.STATE_READY: 'READY',
    MissionState.STATE_PARKUR1: 'PARKUR1',
    MissionState.STATE_PARKUR2: 'PARKUR2',
    MissionState.STATE_PARKUR3: 'PARKUR3',
    MissionState.STATE_DONE: 'DONE',
    MissionState.STATE_EMERGENCY: 'EMERGENCY',
    MissionState.STATE_PARKUR2_FINISH_DETECTED: 'PARKUR2_FINISH_DETECTED',
    MissionState.STATE_HOLD_OR_SAFE_PAUSE: 'HOLD_OR_SAFE_PAUSE',
    MissionState.STATE_PARKUR3_PRECHECK: 'PARKUR3_PRECHECK',
    MissionState.STATE_PARKUR3_GUIDED_READY: 'PARKUR3_GUIDED_READY',
    MissionState.STATE_PARKUR3_TRACKING: 'PARKUR3_TRACKING',
    MissionState.STATE_PARKUR3_TARGET_LOST: 'PARKUR3_TARGET_LOST',
    MissionState.STATE_PARKUR3_FINISHED: 'PARKUR3_FINISHED',
    MissionState.STATE_DONE_HOLD: 'DONE_HOLD',
    MissionState.STATE_PARKUR3_SEARCH: 'PARKUR3_SEARCH',
    MissionState.STATE_PARKUR3_ALIGN: 'PARKUR3_ALIGN',
    MissionState.STATE_PARKUR3_ATTACK: 'PARKUR3_ATTACK',
    MissionState.STATE_PARKUR3_REACQUIRE: 'PARKUR3_REACQUIRE',
    MissionState.STATE_PARKUR3_TERMINAL_ATTACK: 'PARKUR3_TERMINAL_ATTACK',
    MissionState.STATE_PARKUR3_IMPACT_CONFIRMED:
        'PARKUR3_IMPACT_CONFIRMED',
    MissionState.STATE_PARKUR3_ABORT: 'PARKUR3_ABORT',
}


def mission_state_name(value):
    """Return a non-empty, deterministic name for any numeric state."""
    numeric = int(value)
    return MISSION_STATE_NAMES.get(numeric, f'UNKNOWN_{numeric}')
