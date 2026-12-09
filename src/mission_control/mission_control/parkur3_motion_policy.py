"""Pure safety policy for the Parkur-3 MAVROS motion adapter.

Yaw input/output is ROS ``Twist.angular.z``: positive means left/CCW.  The
guidance node already converts camera error to this convention; this policy
must not invert it again.  It contains no terminal/impact perception logic.
"""

from dataclasses import dataclass
import math

from .parkur3_readiness import production_states_consistent


PRECHECK = 'PARKUR3_PRECHECK'
SEARCH = 'PARKUR3_SEARCH'
ALIGN = 'PARKUR3_ALIGN'
ATTACK = 'PARKUR3_ATTACK'
REACQUIRE = 'PARKUR3_REACQUIRE'
TERMINAL = 'PARKUR3_TERMINAL_ATTACK'
IMPACT = 'PARKUR3_IMPACT_CONFIRMED'
DONE = 'DONE_HOLD'
ABORT = 'PARKUR3_ABORT'
PARKUR3 = 'PARKUR3'

MOTION_STATES = {SEARCH, ALIGN, ATTACK, REACQUIRE, TERMINAL}
# SEARCH and REACQUIRE are yaw-only by contract. Keep a second fail-closed
# barrier here so malformed/stale guidance cannot reintroduce blind forward.
FORWARD_STATES = {ATTACK, TERMINAL}


@dataclass(frozen=True)
class MotionDecision:
    forward: float = 0.0
    yaw: float = 0.0
    blocked: bool = True
    reason: str = 'not_ready'


def zero_flush_step(was_streaming, remaining, nonzero, configured_cycles):
    """Return ``(publish_zero, streaming, remaining)`` for stream shutdown."""
    if nonzero:
        return False, True, max(0, int(configured_cycles))
    if was_streaming and remaining > 0:
        remaining -= 1
        return True, remaining > 0, remaining
    return False, False, 0


def decide_motion(*, enable_motion, command_allowed, mavros_connected,
                  vehicle_armed,
                  fcu_mode, expected_mode, mission_state, guidance_state,
                  guidance_age_s, guidance_timeout_s, guidance_data_fresh,
                  proposed_forward,
                  proposed_yaw, max_forward_speed_mps,
                  max_yaw_rate_rad_s,
                  diagnostic_simulation_active=False,
                  runtime_validation_required=False,
                  readiness_fresh=False,
                  runtime_validation_active=False,
                  runtime_validation_passed=False,
                  field_motion_ready=False):
    """Gate and clamp one canonical guidance proposal."""
    checks = (
        ('motion_disabled', bool(enable_motion)),
        ('command_not_allowed', bool(command_allowed)),
        ('readiness_stale',
         not runtime_validation_required or bool(readiness_fresh)),
        ('runtime_validation_inactive',
         not runtime_validation_required or bool(runtime_validation_active)),
        ('runtime_validation_failed',
         not runtime_validation_required or bool(runtime_validation_passed)),
        ('field_motion_not_ready',
         not runtime_validation_required or bool(field_motion_ready)),
        ('mavros_disconnected', bool(mavros_connected)),
        ('vehicle_disarmed', bool(vehicle_armed)),
        ('wrong_mode', str(fcu_mode).upper() == str(expected_mode).upper()),
        ('diagnostic_simulation_active',
         not bool(diagnostic_simulation_active)),
        ('invalid_mission_state',
         mission_state == PARKUR3 or mission_state in MOTION_STATES),
        ('state_mismatch',
         production_states_consistent(mission_state, guidance_state)),
        ('guidance_stale', math.isfinite(guidance_age_s) and
         0.0 <= guidance_age_s <= guidance_timeout_s),
        ('hsv_data_stale', bool(guidance_data_fresh)),
        ('malformed_guidance', all(math.isfinite(value) for value in
                                   (proposed_forward, proposed_yaw))),
    )
    for reason, passed in checks:
        if not passed:
            return MotionDecision(reason=reason)

    max_forward = max(0.0, float(max_forward_speed_mps))
    max_yaw = max(0.0, float(max_yaw_rate_rad_s))
    forward = min(max(0.0, float(proposed_forward)), max_forward)
    if guidance_state not in FORWARD_STATES:
        forward = 0.0
    yaw = min(max(float(proposed_yaw), -max_yaw), max_yaw)
    return MotionDecision(forward, yaw, False, '')
