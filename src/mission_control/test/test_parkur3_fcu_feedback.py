import math
from pathlib import Path
from types import SimpleNamespace

from mission_control.parkur3_fcu_feedback import (
    ImpactMotionEvidenceTracker, VelocitySelection, compare_desired_actual,
    decode_global_position_int, decode_global_position_int_fields,
    decode_gps_raw_int, extract_forward_speed, gps_position_jump_valid,
    gps_position_quality_valid,
    extract_odom_forward_speed, extract_yaw_rate, finite_float,
    normalize_heading_deg, relative_ground_distance_m, sample_fresh,
    select_velocity)


def velocity(value):
    return SimpleNamespace(
        twist=SimpleNamespace(linear=SimpleNamespace(x=value)))


def imu(value):
    return SimpleNamespace(angular_velocity=SimpleNamespace(z=value))


def global_position_fixture(payload64=None, length=28, msgid=33, magic=253):
    return SimpleNamespace(
        magic=magic, len=length, msgid=msgid,
        payload64=payload64 or (
            1751364943212047091,
            866638799910739,
            180,
            281471784124416))


def mavlink_words(data):
    import struct
    padded = data.ljust(((len(data) + 7) // 8) * 8, b'\0')
    return tuple(struct.unpack('<Q', padded[i:i + 8])[0]
                 for i in range(0, len(padded), 8))


def gps_raw_fixture(fix_type=3, eph=80, h_acc_mm=250, length=52):
    import struct
    data = bytearray(52)
    struct.pack_into('<QiiiHHHHBB', data, 0, 1, 407771427, 298923859,
                     0, eph, 100, 0, 0, fix_type, 12)
    struct.pack_into('<I', data, 34, h_acc_mm)
    return SimpleNamespace(magic=253, len=length, msgid=24,
                           payload64=mavlink_words(bytes(data[:length])))


def test_body_forward_velocity_extraction_uses_linear_x():
    assert extract_forward_speed(velocity(1.25)) == 1.25
    assert extract_forward_speed(velocity(-0.4)) == -0.4


def test_imu_yaw_rate_extraction_uses_angular_velocity_z():
    assert extract_yaw_rate(imu(0.31)) == 0.31
    assert extract_yaw_rate(imu(-0.22)) == -0.22


def test_heading_extraction_and_normalization_wraps_canonically():
    assert normalize_heading_deg(228.98) == 228.98
    assert normalize_heading_deg(359 + 5) == 4.0
    assert normalize_heading_deg(2 - 5) == 357.0
    assert 0.0 <= normalize_heading_deg(720.5) < 360.0


def test_freshness_and_individual_sensor_stale_are_independent():
    fresh, age = sample_fresh(10.0, 10.9, 1.0)
    assert fresh and math.isclose(age, 0.9)
    fresh, age = sample_fresh(10.0, 11.01, 1.0)
    assert not fresh and math.isclose(age, 1.01)
    assert sample_fresh(10.0, 11.4, 1.5)[0]
    assert not sample_fresh(None, 11.4, 1.5)[0]


def test_nonfinite_feedback_is_rejected():
    for value in (math.nan, math.inf, -math.inf):
        assert finite_float(value) is None
        assert extract_forward_speed(velocity(value)) is None
        assert extract_yaw_rate(imu(value)) is None
        assert normalize_heading_deg(value) is None


def test_odom_forward_velocity_extraction_is_finite():
    msg = SimpleNamespace(twist=SimpleNamespace(
        twist=SimpleNamespace(linear=SimpleNamespace(x=0.42))))
    assert extract_odom_forward_speed(msg) == 0.42
    msg.twist.twist.linear.x = math.nan
    assert extract_odom_forward_speed(msg) is None


def test_live_global_position_int_fixture_decodes_stationary_ground_speed():
    assert decode_global_position_int(global_position_fixture()) == 0.0
    sample = decode_global_position_int_fields(global_position_fixture())
    assert math.isclose(sample.latitude_deg, 40.7771427)
    assert math.isclose(sample.longitude_deg, 29.8923859)


def test_global_position_int_cm_s_conversion_uses_horizontal_magnitude():
    # Generated dialect layout; vx=300, vy=400, vz=-20 cm/s -> 5 m/s.
    import struct
    data = struct.pack('<IiiiihhhH', 1, 407771427, 298923859, 0, 0,
                       300, 400, -20, 0)
    padded = data.ljust(32, b'\0')
    words = tuple(struct.unpack('<Q', padded[i:i + 8])[0]
                  for i in range(0, 32, 8))
    assert math.isclose(
        decode_global_position_int(global_position_fixture(words)), 5.0)


def test_global_position_int_malformed_and_nonfinite_fail_closed():
    assert decode_global_position_int(global_position_fixture(length=27)) is None
    assert decode_global_position_int(global_position_fixture(msgid=32)) is None
    assert decode_global_position_int(global_position_fixture(magic=254)) is None
    assert decode_global_position_int(global_position_fixture((0, 0, 0))) is None


def test_gps_quality_fix_ekf_accuracy_and_validation_gates():
    quality = decode_gps_raw_int(gps_raw_fixture())
    assert quality.fix_type == 3
    assert quality.eph == 0.8
    assert quality.horizontal_accuracy_m == 0.25
    healthy = SimpleNamespace(estimator_health_available=True,
                              estimator_health_fresh=True,
                              estimator_healthy=True, estimator_flags=831)
    assert gps_position_quality_valid(
        quality, healthy, True, True, True, 1.5, 0.75)
    for fix_type in (1, 2):
        bad_fix = decode_gps_raw_int(gps_raw_fixture(fix_type=fix_type))
        assert not gps_position_quality_valid(
            bad_fix, healthy, True, True, True, 1.5, 0.75)
    unhealthy = SimpleNamespace(estimator_health_available=True,
                                estimator_health_fresh=True,
                                estimator_healthy=False, estimator_flags=167)
    assert not gps_position_quality_valid(
        quality, unhealthy, True, True, True, 1.5, 0.75)
    assert not gps_position_quality_valid(
        quality, healthy, False, True, True, 1.5, 0.75)
    assert not gps_position_quality_valid(
        quality, healthy, True, False, True, 1.5, 0.75)
    assert not gps_position_quality_valid(
        quality, healthy, True, True, False, 1.5, 0.75)
    inaccurate = decode_gps_raw_int(gps_raw_fixture(h_acc_mm=2000))
    assert not gps_position_quality_valid(
        inaccurate, healthy, True, True, True, 1.5, 0.75)


def test_short_distance_and_stationary_noise_geometry():
    origin = (40.7771427, 29.8923859)
    two_m_north = (origin[0] + math.degrees(2.0 / 6371008.8), origin[1])
    assert math.isclose(relative_ground_distance_m(origin, two_m_north),
                        2.0, abs_tol=0.002)
    noisy = (origin[0] + math.degrees(0.3 / 6371008.8), origin[1])
    assert relative_ground_distance_m(origin, noisy) < 0.31
    assert gps_position_jump_valid(origin, noisy, 5.0)
    jump = (origin[0] + math.degrees(20.0 / 6371008.8), origin[1])
    assert not gps_position_jump_valid(origin, jump, 5.0)


def test_velocity_selection_prefers_fresh_local_then_global_then_none():
    local = VelocitySelection(0.2, 10.0, 'LOCAL_BODY', 'base_link')
    odom = VelocitySelection(0.3, 10.0, 'LOCAL_ODOM', 'base_link')
    global_speed = VelocitySelection(0.0, 10.0, 'GLOBAL_POSITION_INT',
                                     'NED_GROUND_SPEED')
    assert select_velocity(10.1, 1.5, local, odom, global_speed).source == 'LOCAL_BODY'
    assert select_velocity(12.0, 1.5, local, None, global_speed).source == 'NONE'
    fresh_global = VelocitySelection(0.0, 12.0, 'GLOBAL_POSITION_INT',
                                     'NED_GROUND_SPEED')
    selected = select_velocity(12.1, 1.5, local, None, fresh_global)
    assert selected.source == 'GLOBAL_POSITION_INT'
    assert selected.speed_mps == 0.0


def test_source_transition_reset_cannot_claim_false_impact():
    tracker = ImpactMotionEvidenceTracker(confirm_samples=1)
    assert not tracker.update(0.2, 0.2, 0.0).detected
    tracker.reset()  # node does this whenever velocity_source changes
    evidence = tracker.update(0.2, None, None)
    assert not evidence.detected
    assert evidence.reason == 'motion_feedback_invalid'


def test_desired_minus_actual_diagnostic_math():
    result = compare_desired_actual(0.50, 0.02, -0.0954, -0.0002)
    assert math.isclose(result.forward_error_mps, 0.48)
    assert math.isclose(result.yaw_rate_error_rps, -0.0952)
    assert compare_desired_actual(math.nan, 0.0, 0.0, 0.0) is None


def test_feedback_node_is_read_only_and_uses_ros_clock():
    source = (Path(__file__).parents[1] / 'mission_control' /
              'parkur3_fcu_feedback_node.py').read_text(encoding='utf-8')
    assert 'self.get_clock().now()' in source
    assert 'time.time' not in source
    assert 'time.monotonic' not in source
    assert 'create_service' not in source
    assert 'create_client' not in source
    forbidden = (
        'SetMode', 'CommandBool', 'CommandLong', 'OverrideRCIn',
        '/mavros/cmd/arming', '/mavros/set_mode', '/mavros/rc/override',
        '/mavros/setpoint_', 'geometry_msgs.msg import Twist\n')
    assert not any(item in source for item in forbidden)
    assert source.count('create_publisher') == 1
    assert "'/parkur3/fcu_feedback'" in source
    assert 'raw/gps_vel' not in source


def test_live_audited_timeout_parameters_are_preserved_in_both_profiles():
    root = Path(__file__).parents[2] / 'mission_control' / 'config'
    production = (root / 'mission_params.yaml').read_text(encoding='utf-8')
    dryrun = (root / 'mission_params_dryrun.yaml').read_text(encoding='utf-8')
    for text in (production, dryrun):
        assert 'imu_timeout_s: 1.0' in text
        assert 'velocity_timeout_s: 1.5' in text
        assert 'heading_timeout_s: 1.5' in text
