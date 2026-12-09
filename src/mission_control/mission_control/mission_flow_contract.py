"""Pure Parkur-1/2 mission indexing and event safety contract."""

import math


HOME_SEQ = 0
FIRST_COURSE_WP_SEQ = 1
MAV_CMD_NAV_WAYPOINT = 16


def mission_at_start(current_seq):
    """Accept HOME or the first navigation item as a fresh FCU mission start."""
    try:
        return int(current_seq) in (HOME_SEQ, FIRST_COURSE_WP_SEQ)
    except (TypeError, ValueError):
        return False


def mission_start_allowed(*, armed, actual_mode, at_start,
                          target_color_required, target_color_ready):
    """Gate a new P1 session without changing FCU mission progress."""
    return bool(
        armed and str(actual_mode).upper() == 'AUTO' and at_start and
        (not target_color_required or target_color_ready))


def p3_done_hold_allowed(*, impact_confirmed, guidance_done,
                         actual_mode):
    """Overall completion requires physical P3 success and confirmed HOLD."""
    return bool(
        impact_confirmed and guidance_done and
        str(actual_mode).upper() == 'HOLD')


def coordinate_is_valid(latitude, longitude):
    """Return whether a mission item carries a finite non-zero WGS84 point."""
    return (
        math.isfinite(latitude) and math.isfinite(longitude) and
        -90.0 <= latitude <= 90.0 and
        -180.0 <= longitude <= 180.0 and
        not (latitude == 0.0 and longitude == 0.0)
    )


def validate_course_mission(waypoints, final_seq, current_seq):
    """
    Validate the exact list-index contract used by mission_manager.

    MAVROS removes the MAVLink ``seq`` field from each Waypoint and preserves
    mission order in ``WaypointList.waypoints``.  Therefore list index is the
    sequence number.  This project reserves index 0 for the FCU HOME item and
    requires course WP1..WPn at indices 1..n.
    """
    final_seq = int(final_seq)
    count = len(waypoints)
    if final_seq < FIRST_COURSE_WP_SEQ:
        return False, 'invalid_final_seq', {}
    if count <= final_seq:
        return False, f'missing_seq_{final_seq}', {}
    if not 0 <= int(current_seq) < count:
        return False, 'current_seq_out_of_range', {}

    targets = {}
    for seq in range(FIRST_COURSE_WP_SEQ, final_seq + 1):
        wp = waypoints[seq]
        if int(wp.command) != MAV_CMD_NAV_WAYPOINT:
            return False, f'non_nav_waypoint_seq_{seq}', {}
        latitude = float(wp.x_lat)
        longitude = float(wp.y_long)
        if not coordinate_is_valid(latitude, longitude):
            return False, f'malformed_seq_{seq}', {}
        targets[seq] = (latitude, longitude)
    return True, 'valid', targets


def accept_reached_event(seq, mission_valid, mission_fresh, connected,
                         final_seq, seen):
    """Accept one in-range reached event once; reject stale/synthetic input."""
    seq = int(seq)
    if not (mission_valid and mission_fresh and connected):
        return False
    if seq < FIRST_COURSE_WP_SEQ or seq > int(final_seq) or seq in seen:
        return False
    # A later event cannot manufacture progress.  HOME/seq0 need not emit a
    # reached event, so WP1 is the only event accepted with an empty history.
    if seq != FIRST_COURSE_WP_SEQ and (seq - 1) not in seen:
        return False
    seen.add(seq)
    return True


def p2_target_authority(*, in_parkur2, connected, armed, mission_valid,
                        mission_session_valid, guided_confirmed,
                        send_target, setpoint_publish, operator_override,
                        emergency, target_valid, obstacle_fresh,
                        obstacle_output_fresh):
    """Return fail-closed P2 target authority and its first blocker."""
    checks = (
        ('wrong_state', in_parkur2),
        ('mavros_disconnected', connected),
        ('vehicle_disarmed', armed),
        ('mission_invalid', mission_valid),
        ('mission_session_stale', mission_session_valid),
        ('guided_not_confirmed', guided_confirmed),
        ('operator_override', not operator_override),
        ('emergency', not emergency),
        ('target_invalid', target_valid),
        ('obstacle_input_stale', obstacle_fresh),
        ('obstacle_output_stale', obstacle_output_fresh),
        ('p2_target_disabled', send_target),
        ('setpoint_publish_disabled', setpoint_publish),
    )
    for reason, passed in checks:
        if not passed:
            return False, reason
    return True, 'ready'


def p2_obstacle_sensor_authority(*, in_parkur2, connected, pipeline_fresh,
                                 operator_override, emergency):
    """P2 perception authority; FCU mode is intentionally not an input."""
    checks = (
        ('wrong_state', in_parkur2),
        ('mavros_disconnected', connected),
        ('obstacle_pipeline_stale', pipeline_fresh),
        ('operator_override', not operator_override),
        ('emergency', not emergency),
    )
    for reason, passed in checks:
        if not passed:
            return False, reason
    return True, 'ready'


def mode_handshake_status(*, connected, actual_mode, expected_mode,
                          operator_override):
    """Return actual-mode confirmation status without trusting service ACKs."""
    if not connected:
        return False, 'mavros_disconnected'
    if operator_override:
        return False, 'operator_override'
    if not expected_mode:
        return False, 'no_expected_mode'
    if str(actual_mode).upper() != str(expected_mode).upper():
        return False, 'actual_mode_mismatch'
    return True, 'confirmed'


def mode_retry_allowed(*, connected, elapsed_s, timeout_s, retry_count,
                       max_retries, since_last_s, retry_interval_s):
    """Bound one generic AUTO/GUIDED/HOLD request engine retry decision."""
    return bool(
        connected and elapsed_s <= timeout_s and
        retry_count < max_retries and
        (since_last_s is None or since_last_s >= retry_interval_s)
    )


def critical_heartbeat_stale(*, active, age_s, timeout_s):
    """Latch-worthy stale decision for an already-active control authority."""
    return bool(active and (not math.isfinite(age_s) or age_s > timeout_s))
