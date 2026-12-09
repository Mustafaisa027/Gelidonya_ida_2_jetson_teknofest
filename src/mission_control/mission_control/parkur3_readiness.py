"""Pure, diagnostic-only Parkur-3 readiness evaluation."""

from dataclasses import dataclass


P3_STATES = {
    'PARKUR3_PRECHECK', 'PARKUR3_GUIDED_READY',
    'PARKUR3_SEARCH', 'PARKUR3_ALIGN',
    'PARKUR3_ATTACK', 'PARKUR3_REACQUIRE',
    'PARKUR3_TERMINAL_ATTACK', 'PARKUR3_IMPACT_CONFIRMED',
}

EKF_CONST_POS_MODE = 128
EKF_UNINITIALIZED = 1024
EKF_GPS_GLITCHING = 32768
EKF_REJECT_FLAGS = (
    EKF_CONST_POS_MODE | EKF_UNINITIALIZED | EKF_GPS_GLITCHING)


def production_states_consistent(mission_state, guidance_state):
    """Match the PARKUR3 parent state or an exact production substate."""
    if guidance_state not in P3_STATES:
        return False
    if (mission_state in ('PARKUR3_PRECHECK', 'PARKUR3_GUIDED_READY') and
            guidance_state == 'PARKUR3_SEARCH'):
        return True
    return mission_state == 'PARKUR3' or mission_state == guidance_state


@dataclass(frozen=True)
class ReadinessInputs:
    mavros_connected: bool = False
    fcu_state_fresh: bool = False
    vehicle_armed: bool = False
    actual_mode: str = ''
    expected_mode: str = 'GUIDED'
    fcu_feedback_fresh: bool = False
    imu_fresh: bool = False
    heading_fresh: bool = False
    velocity_fresh: bool = False
    guidance_fresh: bool = False
    hsv_heartbeat_fresh: bool = False
    target_contract_valid: bool = False
    target_acquired: bool = False
    estimator_health_available: bool = False
    estimator_health_fresh: bool = False
    estimator_healthy: bool = False
    estimator_blocking_reason: str = ''
    estimator_flags: int = 0
    outdoor_velocity_quality_validated: bool = False
    gps_ekf_outdoor_validated: bool = False
    estimator_health_contract_validated: bool = False
    mission_state_fresh: bool = False
    mission_state: str = ''
    guidance_state: str = ''
    diagnostic_simulation_active: bool = False
    field_test_runtime_validation: bool = False


@dataclass(frozen=True)
class ReadinessResult:
    bench_ready: bool
    field_motion_ready: bool
    expected_mode_valid: bool
    all_required_feedback_fresh: bool
    state_consistent: bool
    field_test_runtime_validation_active: bool
    runtime_validation_passed: bool
    runtime_validation_blocking_reasons: tuple
    bench_blocking_reasons: tuple
    field_blocking_reasons: tuple


def evaluate_readiness(inputs):
    expected_mode_valid = (
        str(inputs.expected_mode).upper() == 'GUIDED' and
        str(inputs.actual_mode).upper() == str(inputs.expected_mode).upper())
    state_consistent = (
        inputs.mission_state_fresh and
        production_states_consistent(
            inputs.mission_state, inputs.guidance_state))
    feedback_checks = (
        inputs.fcu_state_fresh, inputs.fcu_feedback_fresh,
        inputs.imu_fresh, inputs.heading_fresh, inputs.velocity_fresh,
        inputs.guidance_fresh, inputs.hsv_heartbeat_fresh)
    all_required_feedback_fresh = all(feedback_checks)

    bench_checks = (
        ('mavros_disconnected', inputs.mavros_connected),
        ('fcu_state_stale', inputs.fcu_state_fresh),
        ('fcu_feedback_stale', inputs.fcu_feedback_fresh),
        ('imu_stale', inputs.imu_fresh),
        ('heading_stale', inputs.heading_fresh),
        ('velocity_transport_stale', inputs.velocity_fresh),
        ('guidance_stale', inputs.guidance_fresh),
        ('hsv_heartbeat_stale', inputs.hsv_heartbeat_fresh),
        ('target_contract_invalid', inputs.target_contract_valid),
    )
    bench_reasons = tuple(
        reason for reason, passed in bench_checks if not passed)

    reject_flags_clear = not (int(inputs.estimator_flags) & EKF_REJECT_FLAGS)
    runtime_checks = (
        ('mavros_disconnected', inputs.mavros_connected),
        ('fcu_state_stale', inputs.fcu_state_fresh),
        ('vehicle_not_armed', inputs.vehicle_armed),
        ('expected_mode_invalid', expected_mode_valid),
        ('fcu_feedback_stale', inputs.fcu_feedback_fresh),
        ('imu_stale', inputs.imu_fresh),
        ('heading_stale', inputs.heading_fresh),
        ('velocity_transport_stale', inputs.velocity_fresh),
        ('guidance_stale', inputs.guidance_fresh),
        ('hsv_heartbeat_stale', inputs.hsv_heartbeat_fresh),
        ('target_contract_invalid', inputs.target_contract_valid),
        ('estimator_health_unavailable', inputs.estimator_health_available),
        ('estimator_health_stale', inputs.estimator_health_fresh),
        ('estimator_unhealthy', inputs.estimator_healthy),
        ('estimator_blocking_reason_present',
         str(inputs.estimator_blocking_reason) == ''),
        ('ekf_reject_flag_active', reject_flags_clear),
        ('mission_state_stale', inputs.mission_state_fresh),
        ('mission_guidance_state_mismatch', state_consistent),
        ('diagnostic_simulation_active',
         not inputs.diagnostic_simulation_active),
    )
    runtime_reasons = tuple(
        reason for reason, passed in runtime_checks if not passed)

    field_reasons = list(bench_reasons)
    field_checks = (
        ('vehicle_not_armed', inputs.vehicle_armed),
        ('expected_mode_invalid', expected_mode_valid),
        ('mission_state_stale', inputs.mission_state_fresh),
        ('mission_guidance_state_mismatch', state_consistent),
        ('diagnostic_simulation_active',
         not inputs.diagnostic_simulation_active),
        ('outdoor_velocity_quality_not_validated',
         inputs.outdoor_velocity_quality_validated),
        ('gps_ekf_outdoor_validation_pending',
         inputs.gps_ekf_outdoor_validated),
        ('estimator_health_unavailable',
         inputs.estimator_health_available),
        ('estimator_health_contract_not_validated',
         inputs.estimator_health_contract_validated),
    )
    if inputs.field_test_runtime_validation:
        field_reasons = list(runtime_reasons)
    else:
        field_reasons.extend(
            reason for reason, passed in field_checks if not passed)
        if (inputs.estimator_health_available and
                inputs.estimator_health_contract_validated and
                not inputs.estimator_healthy):
            field_reasons.append('estimator_unhealthy')

    return ReadinessResult(
        bench_ready=not bench_reasons,
        field_motion_ready=not field_reasons,
        expected_mode_valid=expected_mode_valid,
        all_required_feedback_fresh=all_required_feedback_fresh,
        state_consistent=state_consistent,
        field_test_runtime_validation_active=bool(
            inputs.field_test_runtime_validation),
        runtime_validation_passed=not runtime_reasons,
        runtime_validation_blocking_reasons=runtime_reasons,
        bench_blocking_reasons=bench_reasons,
        field_blocking_reasons=tuple(field_reasons))
