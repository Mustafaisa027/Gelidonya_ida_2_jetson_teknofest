#!/usr/bin/env python3
"""Publish read-only bench/field readiness; never authorize motion."""

import rclpy
from mavros_msgs.msg import State as MavrosState
from rclpy.node import Node

from mission_interfaces.msg import (
    ArduRoverEkfStatus, MissionState, Parkur3FcuFeedback, Parkur3GuidanceStatus,
    Parkur3Readiness)

from .common import COMMAND_QOS, SENSOR_QOS, STATE_QOS, run_ros_node
from .mission_state_contract import mission_state_name
from .parkur3_readiness import ReadinessInputs, evaluate_readiness


class Parkur3ReadinessNode(Node):
    """Aggregate diagnostic evidence without feeding any control path."""

    def __init__(self):
        super().__init__('parkur3_readiness_node')
        defaults = {
            'mavros_state_topic': '/mavros/state',
            'fcu_feedback_topic': '/parkur3/fcu_feedback',
            'guidance_topic': '/parkur3/guidance_status',
            'mission_state_topic': '/mission/state',
            'ekf_status_topic': '/parkur3/ekf_status',
            'readiness_topic': '/parkur3/readiness',
            'expected_mode': 'GUIDED',
            'fcu_state_timeout_s': 2.5,
            'fcu_feedback_timeout_s': 0.5,
            'guidance_timeout_s': 0.5,
            'mission_state_timeout_s': 0.5,
            'estimator_health_timeout_s': 1.5,
            'publish_rate_hz': 5.0,
            'outdoor_velocity_quality_validated': False,
            'gps_ekf_outdoor_validated': False,
            'estimator_health_contract_validated': False,
            'field_test_runtime_validation': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.expected_mode = str(
            self.get_parameter('expected_mode').value).upper()
        self.state_timeout = float(
            self.get_parameter('fcu_state_timeout_s').value)
        self.feedback_timeout = float(
            self.get_parameter('fcu_feedback_timeout_s').value)
        self.guidance_timeout = float(
            self.get_parameter('guidance_timeout_s').value)
        self.mission_timeout = float(
            self.get_parameter('mission_state_timeout_s').value)
        self.estimator_timeout = float(
            self.get_parameter('estimator_health_timeout_s').value)
        self.outdoor_validated = bool(self.get_parameter(
            'outdoor_velocity_quality_validated').value)
        self.gps_ekf_validated = bool(self.get_parameter(
            'gps_ekf_outdoor_validated').value)
        self.estimator_contract_validated = bool(self.get_parameter(
            'estimator_health_contract_validated').value)
        self.field_test_runtime_validation = bool(self.get_parameter(
            'field_test_runtime_validation').value)

        self.fcu_state = self.feedback = self.guidance = None
        self.fcu_state_at = self.feedback_at = self.guidance_at = None
        self.mission_state_at = None
        self.mission_state = ''
        self.estimator_status = None
        self.estimator_status_at = None

        self.readiness_pub = self.create_publisher(
            Parkur3Readiness,
            str(self.get_parameter('readiness_topic').value), STATE_QOS)
        self.create_subscription(
            MavrosState, str(self.get_parameter('mavros_state_topic').value),
            self.on_fcu_state, SENSOR_QOS)
        self.create_subscription(
            Parkur3FcuFeedback,
            str(self.get_parameter('fcu_feedback_topic').value),
            self.on_feedback, COMMAND_QOS)
        self.create_subscription(
            Parkur3GuidanceStatus,
            str(self.get_parameter('guidance_topic').value),
            self.on_guidance, COMMAND_QOS)
        self.create_subscription(
            MissionState,
            str(self.get_parameter('mission_state_topic').value),
            self.on_mission, STATE_QOS)
        self.create_subscription(
            ArduRoverEkfStatus,
            str(self.get_parameter('ekf_status_topic').value),
            self.on_estimator, STATE_QOS)
        rate = max(1.0, float(
            self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate, self.publish_readiness)

    def _now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def _fresh(received_s, now_s, timeout_s):
        return (received_s is not None and
                0.0 <= now_s - received_s <= timeout_s)

    def on_fcu_state(self, msg):
        self.fcu_state = msg
        self.fcu_state_at = self._now_s()

    def on_feedback(self, msg):
        self.feedback = msg
        self.feedback_at = self._now_s()

    def on_guidance(self, msg):
        self.guidance = msg
        self.guidance_at = self._now_s()

    def on_mission(self, msg):
        self.mission_state = mission_state_name(msg.state)
        self.mission_state_at = self._now_s()

    def on_estimator(self, msg):
        self.estimator_status = msg
        self.estimator_status_at = self._now_s()

    def publish_readiness(self):
        now_s = self._now_s()
        state_fresh = self._fresh(
            self.fcu_state_at, now_s, self.state_timeout)
        feedback_fresh = self._fresh(
            self.feedback_at, now_s, self.feedback_timeout)
        guidance_fresh = self._fresh(
            self.guidance_at, now_s, self.guidance_timeout)
        mission_state_fresh = self._fresh(
            self.mission_state_at, now_s, self.mission_timeout)
        estimator_transport_fresh = self._fresh(
            self.estimator_status_at, now_s, self.estimator_timeout)
        estimator = self.estimator_status
        estimator_fresh = bool(
            estimator_transport_fresh and estimator and
            estimator.estimator_health_fresh)
        estimator_available = bool(
            estimator_fresh and estimator.estimator_health_available)
        estimator_healthy = bool(
            estimator_available and estimator.estimator_healthy)
        feedback = self.feedback
        guidance = self.guidance
        inputs = ReadinessInputs(
            mavros_connected=bool(
                state_fresh and self.fcu_state and self.fcu_state.connected),
            fcu_state_fresh=state_fresh,
            vehicle_armed=bool(
                state_fresh and self.fcu_state and self.fcu_state.armed),
            actual_mode=(str(self.fcu_state.mode)
                         if state_fresh and self.fcu_state else ''),
            expected_mode=self.expected_mode,
            fcu_feedback_fresh=feedback_fresh,
            imu_fresh=bool(
                feedback_fresh and feedback and feedback.yaw_rate_valid),
            heading_fresh=bool(
                feedback_fresh and feedback and feedback.heading_valid),
            velocity_fresh=bool(
                feedback_fresh and feedback and
                feedback.forward_speed_valid),
            guidance_fresh=bool(
                guidance_fresh and feedback_fresh and feedback and
                feedback.guidance_fresh),
            hsv_heartbeat_fresh=bool(
                guidance_fresh and guidance and
                guidance.hsv_heartbeat_fresh),
            target_contract_valid=bool(
                guidance_fresh and guidance and guidance.servo8_valid and
                guidance.target_color_known),
            target_acquired=bool(
                guidance_fresh and guidance and guidance.target_locked and
                guidance.confirmation_depth_consistent),
            estimator_health_available=estimator_available,
            estimator_health_fresh=estimator_fresh,
            estimator_healthy=estimator_healthy,
            estimator_blocking_reason=(
                str(estimator.estimator_blocking_reason)
                if estimator_transport_fresh and estimator
                else 'estimator_status_stale'),
            estimator_flags=(
                int(estimator.estimator_flags)
                if estimator_transport_fresh and estimator else 0),
            outdoor_velocity_quality_validated=self.outdoor_validated,
            gps_ekf_outdoor_validated=self.gps_ekf_validated,
            estimator_health_contract_validated=(
                self.estimator_contract_validated),
            mission_state_fresh=mission_state_fresh,
            mission_state=self.mission_state,
            guidance_state=(str(guidance.production_p3_state)
                            if guidance_fresh and guidance else ''),
            diagnostic_simulation_active=bool(
                guidance_fresh and guidance and
                guidance.simulate_p3_active),
            field_test_runtime_validation=(
                self.field_test_runtime_validation))
        result = evaluate_readiness(inputs)

        msg = Parkur3Readiness()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'parkur3_readiness'
        for name in (
                'mavros_connected', 'fcu_state_fresh', 'vehicle_armed',
                'fcu_feedback_fresh', 'imu_fresh', 'heading_fresh',
                'velocity_fresh', 'guidance_fresh',
                'hsv_heartbeat_fresh', 'target_contract_valid',
                'target_acquired', 'estimator_health_available',
                'estimator_healthy', 'outdoor_velocity_quality_validated',
                'gps_ekf_outdoor_validated',
                'estimator_health_contract_validated',
                'mission_state_fresh', 'diagnostic_simulation_active'):
            setattr(msg, name, bool(getattr(inputs, name)))
        msg.actual_mode = inputs.actual_mode
        msg.expected_mode = inputs.expected_mode
        msg.expected_mode_valid = result.expected_mode_valid
        msg.all_required_feedback_fresh = (
            result.all_required_feedback_fresh)
        msg.mission_state = inputs.mission_state
        msg.guidance_state = inputs.guidance_state
        msg.diagnostic_guidance_state = (
            str(guidance.controller_state)
            if guidance_fresh and guidance else '')
        msg.state_consistent = result.state_consistent
        msg.bench_ready = result.bench_ready
        msg.field_motion_ready = result.field_motion_ready
        msg.field_test_runtime_validation_active = (
            result.field_test_runtime_validation_active)
        msg.runtime_validation_passed = result.runtime_validation_passed
        msg.runtime_validation_blocking_reasons = list(
            result.runtime_validation_blocking_reasons)
        msg.estimator_health_fresh = estimator_fresh
        msg.estimator_degraded = bool(
            estimator_fresh and estimator and estimator.estimator_degraded)
        msg.estimator_health_age = (
            float(estimator.estimator_health_age)
            if estimator_transport_fresh and estimator else -1.0)
        msg.estimator_flags = (
            int(estimator.estimator_flags)
            if estimator_transport_fresh and estimator else 0)
        msg.velocity_variance = (
            float(estimator.velocity_variance)
            if estimator_transport_fresh and estimator else 0.0)
        msg.pos_horiz_variance = (
            float(estimator.pos_horiz_variance)
            if estimator_transport_fresh and estimator else 0.0)
        msg.compass_variance = (
            float(estimator.compass_variance)
            if estimator_transport_fresh and estimator else 0.0)
        msg.estimator_blocking_reason = (
            str(estimator.estimator_blocking_reason)
            if estimator_transport_fresh and estimator
            else 'estimator_status_stale')
        msg.bench_blocking_reasons = list(result.bench_blocking_reasons)
        msg.field_blocking_reasons = list(result.field_blocking_reasons)
        self.readiness_pub.publish(msg)


def main(args=None):
    run_ros_node(Parkur3ReadinessNode, args=args)


if __name__ == '__main__':
    main()
