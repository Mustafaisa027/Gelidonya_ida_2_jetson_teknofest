#!/usr/bin/env python3
"""Single production Parkur-3 motion authority.

Consumes canonical guidance and publishes ``Twist`` on the legacy-proven
MAVROS velocity interface.  It never arms, changes mode, writes PWM, or uses RC
override.  Guidance yaw is already ROS angular.z: positive is left/CCW.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import State as MavrosState
from rclpy.node import Node

from mission_interfaces.msg import (
    MissionState, Parkur3GuidanceStatus, Parkur3MotionStatus,
    Parkur3Readiness)

from .common import COMMAND_QOS, STATE_QOS, Topics, run_ros_node
from .mission_state_contract import mission_state_name
from .parkur3_motion_policy import decide_motion, zero_flush_step


class Parkur3MotionAdapterNode(Node):
    """Apply gates and units conversion without duplicating guidance logic."""

    def __init__(self):
        super().__init__('parkur3_motion_adapter_node')
        defaults = {
            'enable_motion': False,
            'command_allowed': False,
            'expected_fcu_mode': 'GUIDED',
            'guidance_timeout_s': 0.40,
            'mission_state_timeout_s': 0.50,
            'max_forward_speed_mps': 0.50,
            'max_yaw_rate_rad_s': 0.40,
            'command_rate_hz': 10.0,
            'zero_flush_cycles': 3,
            'readiness_timeout_s': 0.50,
            'guidance_topic': '/parkur3/guidance_status',
            'readiness_topic': '/parkur3/readiness',
            'motion_status_topic': '/parkur3/motion_status',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.command_allowed = bool(
            self.get_parameter('command_allowed').value)
        self.expected_mode = str(
            self.get_parameter('expected_fcu_mode').value).upper()
        self.timeout = max(0.01, float(
            self.get_parameter('guidance_timeout_s').value))
        self.mission_timeout = max(0.01, float(
            self.get_parameter('mission_state_timeout_s').value))
        self.max_forward = max(0.0, float(
            self.get_parameter('max_forward_speed_mps').value))
        self.max_yaw = max(0.0, float(
            self.get_parameter('max_yaw_rate_rad_s').value))
        self.zero_flush_cycles = max(0, int(
            self.get_parameter('zero_flush_cycles').value))
        self.readiness_timeout = max(0.01, float(
            self.get_parameter('readiness_timeout_s').value))

        self.mavros_connected = False
        self.vehicle_armed = False
        self.fcu_mode = ''
        self.mission_state = ''
        self.guidance = None
        self.guidance_received_at = None
        self.mission_state_received_at = None
        self.readiness = None
        self.readiness_received_at = None
        self.was_streaming_nonzero = False
        self.zero_cycles_remaining = 0

        self.velocity_pub = self.create_publisher(
            Twist, Topics.MAVROS_SETPOINT_VEL, COMMAND_QOS)
        self.status_pub = self.create_publisher(
            Parkur3MotionStatus,
            str(self.get_parameter('motion_status_topic').value), STATE_QOS)
        self.create_subscription(
            Parkur3GuidanceStatus,
            str(self.get_parameter('guidance_topic').value),
            self.on_guidance, COMMAND_QOS)
        self.create_subscription(
            MissionState, Topics.MISSION_STATE, self.on_mission, STATE_QOS)
        self.create_subscription(
            MavrosState, Topics.MAVROS_STATE, self.on_mavros, COMMAND_QOS)
        self.create_subscription(
            Parkur3Readiness,
            str(self.get_parameter('readiness_topic').value),
            self.on_readiness, STATE_QOS)
        rate = max(1.0, float(self.get_parameter('command_rate_hz').value))
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().warn(
            'Parkur3 motion adapter ready: '
            f'enable_motion={self.enable_motion}, '
            f'command_allowed={self.command_allowed}; no mode/arming authority')

    def on_guidance(self, msg):
        self.guidance = msg
        self.guidance_received_at = self.get_clock().now()

    def on_mission(self, msg):
        self.mission_state = mission_state_name(msg.state)
        self.mission_state_received_at = self.get_clock().now()

    def on_mavros(self, msg):
        self.mavros_connected = bool(msg.connected)
        self.vehicle_armed = bool(msg.armed)
        self.fcu_mode = str(msg.mode)

    def on_readiness(self, msg):
        self.readiness = msg
        self.readiness_received_at = self.get_clock().now()

    def on_timer(self):
        age = math.inf
        if self.guidance_received_at is not None:
            age = (self.get_clock().now() -
                   self.guidance_received_at).nanoseconds / 1e9
        guidance_state = (
            str(self.guidance.production_p3_state) if self.guidance else '')
        mission_age = math.inf
        if self.mission_state_received_at is not None:
            mission_age = (
                self.get_clock().now() -
                self.mission_state_received_at).nanoseconds / 1e9
        mission_state = (
            self.mission_state
            if 0.0 <= mission_age <= self.mission_timeout else '')
        diagnostic_simulation_active = bool(
            self.guidance and self.guidance.simulate_p3_active)
        readiness_age = math.inf
        if self.readiness_received_at is not None:
            readiness_age = (self.get_clock().now() -
                             self.readiness_received_at).nanoseconds / 1e9
        readiness_fresh = (
            math.isfinite(readiness_age) and
            0.0 <= readiness_age <= self.readiness_timeout)
        # The only profile that opens both physical authority switches is the
        # race-authorized profile.  Once open, absence/death of readiness must
        # fail closed rather than silently disabling this gate.
        runtime_validation_required = bool(
            self.enable_motion and self.command_allowed)
        proposed_forward = (
            float(self.guidance.proposed_linear_speed)
            if self.guidance else math.nan)
        proposed_yaw = (
            float(self.guidance.proposed_yaw_rate)
            if self.guidance else math.nan)
        decision = decide_motion(
            enable_motion=self.enable_motion,
            command_allowed=self.command_allowed,
            mavros_connected=self.mavros_connected,
            vehicle_armed=self.vehicle_armed,
            fcu_mode=self.fcu_mode, expected_mode=self.expected_mode,
            mission_state=mission_state,
            guidance_state=guidance_state,
            guidance_age_s=age, guidance_timeout_s=self.timeout,
            guidance_data_fresh=bool(
                self.guidance and self.guidance.detection_fresh),
            proposed_forward=proposed_forward, proposed_yaw=proposed_yaw,
            max_forward_speed_mps=self.max_forward,
            max_yaw_rate_rad_s=self.max_yaw,
            diagnostic_simulation_active=diagnostic_simulation_active,
            runtime_validation_required=runtime_validation_required,
            readiness_fresh=readiness_fresh,
            runtime_validation_active=bool(
                self.readiness and
                self.readiness.field_test_runtime_validation_active),
            runtime_validation_passed=bool(
                self.readiness and self.readiness.runtime_validation_passed),
            field_motion_ready=bool(
                self.readiness and self.readiness.field_motion_ready))

        nonzero = not decision.blocked and (
            abs(decision.forward) > 1e-9 or abs(decision.yaw) > 1e-9)
        publish_zero, streaming, remaining = zero_flush_step(
            self.was_streaming_nonzero, self.zero_cycles_remaining,
            nonzero, self.zero_flush_cycles)
        if nonzero:
            twist = Twist()
            twist.linear.x = decision.forward
            twist.angular.z = decision.yaw  # no second sign inversion
            self.velocity_pub.publish(twist)
        elif publish_zero:
            self.velocity_pub.publish(Twist())
        self.was_streaming_nonzero = streaming
        self.zero_cycles_remaining = remaining

        status = Parkur3MotionStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = 'parkur3_motion_adapter'
        status.state = self.mission_state
        status.enable_motion = self.enable_motion
        status.command_allowed = self.command_allowed
        status.mavros_connected = self.mavros_connected
        status.fcu_mode = self.fcu_mode
        status.guidance_fresh = math.isfinite(age) and age <= self.timeout
        status.guidance_age_s = float(age if math.isfinite(age) else -1.0)
        status.proposed_forward = float(
            proposed_forward if math.isfinite(proposed_forward) else 0.0)
        status.proposed_yaw = float(
            proposed_yaw if math.isfinite(proposed_yaw) else 0.0)
        status.applied_forward = float(decision.forward if nonzero else 0.0)
        status.applied_yaw = float(decision.yaw if nonzero else 0.0)
        status.blocked = bool(decision.blocked)
        status.blocked_reason = decision.reason
        self.status_pub.publish(status)


def main(args=None):
    run_ros_node(Parkur3MotionAdapterNode, args=args)


if __name__ == '__main__':
    main()
