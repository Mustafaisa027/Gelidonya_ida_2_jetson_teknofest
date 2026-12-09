"""Pure TEKNOFEST Parkur-3 HSV guidance state machine.

This module has no ROS, MAVROS or vehicle-command imports.  Its outputs are
proposals only; the production safety gates remain outside this class.
"""

from dataclasses import dataclass
import math


@dataclass
class P3Output:
    state: str
    previous_state: str
    reason: str
    forward_mps: float = 0.0
    yaw_rate_rps: float = 0.0
    search_stage: int = 0
    terminal_attack: bool = False
    impact_candidate: bool = False
    impact_confirmed: bool = False
    request_guided: bool = False
    request_hold: bool = False
    abort_reason: str = ''
    search_phase: str = ''
    search_reference_heading_deg: float = math.nan
    search_target_heading_deg: float = math.nan
    search_advance_distance_m: float = 0.0
    search_advance_count: int = 0


class Parkur3StateMachine:
    """Deterministic fixed-target contact mission controller."""

    PRECHECK = 'PARKUR3_PRECHECK'
    SEARCH = 'PARKUR3_SEARCH'
    ALIGN = 'PARKUR3_ALIGN'
    ATTACK = 'PARKUR3_ATTACK'
    REACQUIRE = 'PARKUR3_REACQUIRE'
    TERMINAL = 'PARKUR3_TERMINAL_ATTACK'
    IMPACT = 'PARKUR3_IMPACT_CONFIRMED'
    DONE = 'DONE_HOLD'
    ABORT = 'PARKUR3_ABORT'

    def __init__(self, **cfg):
        self.cfg = cfg
        self.state = self.PRECHECK
        self.entered_at = None
        self.aligned_since = None
        self.lost_since = None
        self.terminal_since = None
        self.terminal_commit_budget_s = None
        self.impact_since = None
        self.last_yaw_sign = 1.0
        self.latched_abort_reason = ''
        self.search_phase = 'SEARCH_CENTER_INITIAL'
        self.search_reference_heading_deg = math.nan
        self.search_target_heading_deg = math.nan
        self.search_settled_since = None
        # Compatibility telemetry only. Forward search was removed from the
        # production contract; these fields remain zero for existing tools.
        self.search_advance_count = 0
        self.advance_distance_m = 0.0
        self.depth_invalid_since = None

    def reset(self, now_s=0.0):
        self.state = self.PRECHECK
        self.entered_at = float(now_s)
        self.aligned_since = None
        self.lost_since = None
        self.terminal_since = None
        self.terminal_commit_budget_s = None
        self.impact_since = None
        self.last_yaw_sign = 1.0
        self.latched_abort_reason = ''
        self.search_phase = 'SEARCH_CENTER_INITIAL'
        self.search_reference_heading_deg = math.nan
        self.search_target_heading_deg = math.nan
        self.search_settled_since = None
        self.search_advance_count = 0
        self.advance_distance_m = 0.0
        self.depth_invalid_since = None

    def snapshot(self, reason='steady'):
        """Return stopped state diagnostics without advancing the machine."""
        return P3Output(
            state=self.state, previous_state=self.state, reason=reason,
            abort_reason=self.latched_abort_reason)

    def _transition(self, state, now_s, reason):
        previous = self.state
        if state != self.state:
            self.state = state
            self.entered_at = float(now_s)
            self.aligned_since = None
            if state != self.TERMINAL:
                self.terminal_since = None
                self.terminal_commit_budget_s = None
            if state not in (self.ATTACK, self.REACQUIRE, self.TERMINAL):
                self.lost_since = None
            if state == self.ABORT:
                self.latched_abort_reason = str(reason)
        return previous, reason

    def _yaw(self, error_deg):
        # ROS angular.z: positive is left/CCW. Camera target left has negative
        # pixel error and negative atan2 yaw, so negate to command left.
        # yaw_gain is configured in (rad/s)/deg. Do not convert the input to
        # radians before applying it; that would attenuate by another 57.3x.
        rate = -float(error_deg) * self.cfg['yaw_gain']
        limit = math.radians(self.cfg['max_yaw_rate_deg_s'])
        return max(-limit, min(limit, rate))

    def _terminal_commit_budget(self, depth_m):
        minimum = max(0.0, self.cfg['terminal_commit_min_s'])
        maximum = max(0.0, self.cfg['terminal_commit_max_s'])
        if depth_m > 0.0 and self.cfg['terminal_speed_mps'] > 0.0:
            travel_m = max(0.0, depth_m - self.cfg['impact_depth_m'])
            required = (
                travel_m / self.cfg['terminal_speed_mps'] +
                self.cfg['impact_confirm_s'])
            return min(maximum, max(minimum, required))
        return min(maximum, minimum)

    @staticmethod
    def _wrap_heading_error(target_deg, actual_deg):
        return (float(target_deg) - float(actual_deg) + 180.0) % 360.0 - 180.0

    def _heading_command(self, target_deg, actual_deg):
        if not all(math.isfinite(value) for value in (target_deg, actual_deg)):
            return 0.0, math.inf
        error = self._wrap_heading_error(target_deg, actual_deg)
        # Compass heading grows clockwise; ROS angular.z grows CCW.
        yaw = -math.radians(error) * self.cfg.get('search_heading_kp', 0.8)
        limit = self.cfg.get('search_yaw_rate_rps', math.radians(6.0))
        return max(-limit, min(limit, yaw)), error

    def _settled(self, within_tolerance, now_s):
        if not within_tolerance:
            self.search_settled_since = None
            return False
        if self.search_settled_since is None:
            self.search_settled_since = float(now_s)
            return False
        return now_s - self.search_settled_since >= self.cfg.get(
            'search_settle_s', 0.5)

    def _search_update(self, now_s, heading_deg):
        """Run one finite, yaw-only search sequence around entry heading."""
        if not math.isfinite(self.search_reference_heading_deg):
            if not math.isfinite(heading_deg):
                return 0.0, 0.0, 0
            self.search_reference_heading_deg = float(heading_deg) % 360.0
        tolerance = self.cfg.get('search_heading_tolerance_deg', 1.5)
        reference = self.search_reference_heading_deg
        small = min(5.0, max(0.0, self.cfg.get(
            'search_initial_half_angle_deg', 5.0)))
        wide = min(10.0, max(small, self.cfg.get(
            'search_second_half_angle_deg', 10.0)))
        phases = (
            ('SEARCH_CENTER_INITIAL', 0.0, 1),
            ('SEARCH_TO_POSITIVE_5', small, 1),
            ('SEARCH_RETURN_CENTER_1', 0.0, 1),
            ('SEARCH_TO_NEGATIVE_5', -small, 1),
            ('SEARCH_RETURN_CENTER_2', 0.0, 1),
            ('SEARCH_TO_POSITIVE_10', wide, 2),
            ('SEARCH_RETURN_CENTER_3', 0.0, 2),
            ('SEARCH_TO_NEGATIVE_10', -wide, 2),
        )
        phase_index = next(
            (index for index, item in enumerate(phases)
             if item[0] == self.search_phase), 0)
        _, offset_deg, stage = phases[phase_index]
        target = (reference + offset_deg) % 360.0
        self.search_target_heading_deg = target
        yaw, error = self._heading_command(target, heading_deg)
        settled = self._settled(abs(error) <= tolerance, now_s)
        if settled:
            if phase_index == len(phases) - 1:
                return 0.0, 0.0, -1
            self.search_phase = phases[phase_index + 1][0]
            self.search_settled_since = None
        return 0.0, yaw, stage

    def _reacquire_update(self, now_s, heading_deg):
        """Hold position and yaw toward one bounded side of entry heading."""
        if not math.isfinite(self.search_reference_heading_deg):
            return 0.0
        window = min(10.0, max(0.0, self.cfg['reacquire_window_deg']))
        offset = window if self.last_yaw_sign > 0.0 else -window
        target = (self.search_reference_heading_deg + offset) % 360.0
        yaw, _ = self._heading_command(target, heading_deg)
        return yaw

    def update(self, now_s, active, precheck_ok, target_detected,
               target_locked, yaw_error_deg, depth_m, bbox_area_ratio,
               impact_motion_evidence=False, abort_reason='',
               precheck_failure_reason='', actual_heading_deg=math.nan,
               local_xy=None, local_position_valid=False,
               position_source='NONE', horizontal_accuracy_m=math.inf,
               pixel_error_x_norm=None, depth_valid=True):
        now_s = float(now_s)
        if not active:
            self.reset(now_s)
            return P3Output(self.PRECHECK, self.PRECHECK, 'inactive')
        if self.entered_at is None:
            self.entered_at = now_s
        previous, reason = self.state, 'steady'

        if self.state in (self.ABORT, self.DONE):
            pass
        elif abort_reason:
            previous, reason = self._transition(self.ABORT, now_s, abort_reason)
        elif self.state != self.PRECHECK and not precheck_ok:
            previous, reason = self._transition(
                self.ABORT, now_s,
                precheck_failure_reason or 'precheck_lost')
        elif self.state == self.PRECHECK:
            if precheck_ok:
                if math.isfinite(actual_heading_deg):
                    self.search_reference_heading_deg = (
                        float(actual_heading_deg) % 360.0)
                previous, reason = self._transition(
                    self.SEARCH, now_s, 'precheck_passed')
        elif self.state == self.SEARCH:
            if target_locked:
                previous, reason = self._transition(self.ALIGN, now_s, 'target_confirmed')
        elif self.state == self.ALIGN:
            if not target_detected or not target_locked:
                previous, reason = self._transition(self.REACQUIRE, now_s, 'target_lost')
            elif abs(yaw_error_deg) <= self.cfg['align_enter_deg']:
                if self.aligned_since is None:
                    self.aligned_since = now_s
                elif now_s - self.aligned_since >= self.cfg['align_hold_s']:
                    previous, reason = self._transition(self.ATTACK, now_s, 'alignment_held')
            elif abs(yaw_error_deg) >= self.cfg['align_exit_deg']:
                self.aligned_since = None
        elif self.state == self.ATTACK:
            if not target_detected or not target_locked:
                if self.lost_since is None:
                    self.lost_since = now_s
                elif now_s - self.lost_since > self.cfg['target_lost_grace_s']:
                    previous, reason = self._transition(
                        self.REACQUIRE, now_s, 'target_loss_grace_expired')
            else:
                self.lost_since = None
                if depth_valid:
                    self.depth_invalid_since = None
                elif self.depth_invalid_since is None:
                    self.depth_invalid_since = now_s
                elif now_s - self.depth_invalid_since > self.cfg.get(
                        'depth_invalid_grace_s', 0.35):
                    previous, reason = self._transition(
                        self.REACQUIRE, now_s, 'depth_invalid_grace_expired')
                self.last_yaw_sign = -1.0 if yaw_error_deg < 0.0 else 1.0
                # Terminal taahhut yalniz GECERLI depth ile acilir. Depth
                # gecersizken tek olcut bbox alani kalir; o da mesafe kaniti
                # degildir ve arac kor bir ileri taahhude girer.
                if depth_valid:
                    terminal = ((depth_m > 0.0 and depth_m <= self.cfg['terminal_depth_m']) or
                                bbox_area_ratio >= self.cfg['terminal_bbox_ratio'])
                    if terminal and abs(yaw_error_deg) <= self.cfg['attack_yaw_hard_deg']:
                        previous, reason = self._transition(
                            self.TERMINAL, now_s, 'terminal_threshold')
                        self.terminal_since = now_s
                        self.terminal_commit_budget_s = (
                            self._terminal_commit_budget(depth_m))
        elif self.state == self.REACQUIRE:
            if target_locked:
                previous, reason = self._transition(self.ALIGN, now_s, 'target_reacquired')
            elif now_s - self.entered_at >= self.cfg['reacquire_timeout_s']:
                previous, reason = self._transition(
                    self.ABORT, now_s, 'reacquire_timeout')
        elif self.state == self.TERMINAL:
            close = ((depth_m > 0.0 and depth_m <= self.cfg['impact_depth_m']) or
                     bbox_area_ratio >= self.cfg['impact_bbox_ratio'])
            candidate = close and (target_detected or
                                   now_s - self.terminal_since <=
                                   self.terminal_commit_budget_s)
            if candidate:
                if self.impact_since is None:
                    self.impact_since = now_s
                visual_held = now_s - self.impact_since >= self.cfg['impact_confirm_s']
                if visual_held and (impact_motion_evidence or
                                    self.cfg['allow_visual_only_impact']):
                    previous, reason = self._transition(
                        self.IMPACT, now_s, 'impact_evidence_confirmed')
            else:
                self.impact_since = None
            if self.state == self.TERMINAL and (
                    now_s - self.terminal_since >
                    self.terminal_commit_budget_s):
                previous, reason = self._transition(
                    self.REACQUIRE, now_s, 'terminal_commit_timeout')
        elif self.state == self.IMPACT:
            previous, reason = self._transition(self.DONE, now_s, 'impact_latched')

        forward = 0.0
        yaw = 0.0
        stage = 0
        if self.state == self.SEARCH:
            if now_s - self.entered_at >= self.cfg['search_timeout_s']:
                previous, reason = self._transition(
                    self.ABORT, now_s, 'search_timeout')
                forward = yaw = 0.0
            else:
                forward, yaw, stage = self._search_update(
                    now_s, actual_heading_deg)
                if stage < 0:
                    previous, reason = self._transition(
                        self.ABORT, now_s, 'search_sequence_exhausted')
                    forward = yaw = 0.0
        elif self.state == self.REACQUIRE:
            yaw = self._reacquire_update(now_s, actual_heading_deg)
        elif self.state in (self.ALIGN, self.ATTACK):
            normalized = (
                max(-1.0, min(1.0, float(pixel_error_x_norm)))
                if pixel_error_x_norm is not None else
                max(-1.0, min(1.0, float(yaw_error_deg) / 45.0)))
            # Image x grows right; positive ROS yaw turns left, hence negative.
            yaw = max(-self.cfg.get('max_yaw_rate_rps', 0.2), min(
                self.cfg.get('max_yaw_rate_rps', 0.2),
                -normalized * self.cfg.get('attack_yaw_kp', 0.6)))
            if self.state == self.ATTACK and target_detected:
                error = abs(normalized)
                if error < self.cfg.get('attack_error_fast_norm', 0.08):
                    forward = self.cfg.get('attack_speed_fast_mps', 0.20)
                elif error < self.cfg.get('attack_error_medium_norm', 0.20):
                    forward = self.cfg.get('attack_speed_medium_mps', 0.15)
                elif error < self.cfg.get('attack_error_slow_norm', 0.35):
                    forward = self.cfg.get('attack_speed_slow_mps', 0.08)
                else:
                    forward = 0.0
                if not depth_valid:
                    forward = 0.0
                elif depth_m > 0.0 and depth_m <= self.cfg.get(
                        'depth_slow_distance_m', 2.0):
                    forward = min(
                        forward, self.cfg.get('depth_near_speed_mps', 0.12))
        elif self.state == self.TERMINAL:
            forward = (
                self.cfg['terminal_speed_mps']
                if (not target_detected or
                    abs(yaw_error_deg) <= self.cfg['attack_yaw_hard_deg'])
                else 0.0)
            normalized = (
                max(-1.0, min(1.0, float(pixel_error_x_norm)))
                if pixel_error_x_norm is not None else
                max(-1.0, min(1.0, float(yaw_error_deg) / 45.0)))
            yaw = max(-self.cfg.get('max_yaw_rate_rps', 0.2), min(
                self.cfg.get('max_yaw_rate_rps', 0.2),
                -normalized * self.cfg.get('attack_yaw_kp', 0.6))) \
                if target_detected else 0.0

        return P3Output(
            self.state, previous, reason, forward, yaw, stage,
            self.state == self.TERMINAL,
            self.impact_since is not None,
            self.state in (self.IMPACT, self.DONE),
            self.state not in (self.PRECHECK, self.ABORT, self.DONE),
            self.state in (self.ABORT, self.IMPACT, self.DONE),
            self.latched_abort_reason, self.search_phase,
            self.search_reference_heading_deg, self.search_target_heading_deg,
            self.advance_distance_m, self.search_advance_count)


class DiagnosticP3Lifecycle:
    """Own reset edges for one diagnostic machine, without vehicle actions."""

    def __init__(self, machine):
        self.machine = machine
        self.active = False

    def set_active(self, active, now_s):
        active = bool(active)
        started = active and not self.active
        stopped = self.active and not active
        if started or stopped:
            self.machine.reset(now_s)
        self.active = active
        return started, stopped
