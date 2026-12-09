#!/usr/bin/env python3
"""Read-only CUAV/MAVROS feedback and desired-vs-actual diagnostics."""

import math

from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State as MavrosState
from mavros_msgs.msg import Mavlink
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64

from mission_interfaces.msg import Parkur3FcuFeedback, Parkur3GuidanceStatus
from mission_interfaces.msg import ArduRoverEkfStatus

from .common import COMMAND_QOS, SENSOR_QOS, run_ros_node
from .parkur3_fcu_feedback import (
    ImpactMotionEvidenceTracker, compare_desired_actual,
    VelocitySelection, decode_global_position_int_fields, decode_gps_raw_int,
    extract_forward_speed, gps_position_jump_valid, gps_position_quality_valid,
    extract_local_xy, extract_odom_forward_speed, extract_yaw_rate,
    finite_float, normalize_heading_deg, sample_fresh, select_velocity)


class Parkur3FcuFeedbackNode(Node):
    """Subscribe to FCU measurements; publish diagnostics, never commands."""

    def __init__(self):
        super().__init__('parkur3_fcu_feedback_node')
        defaults = {
            'imu_topic': '/mavros/imu/data',
            'velocity_body_topic': '/mavros/local_position/velocity_body',
            'heading_topic': '/mavros/global_position/compass_hdg',
            'local_odom_topic': '/mavros/local_position/odom',
            'mavros_state_topic': '/mavros/state',
            'guidance_topic': '/parkur3/guidance_status',
            'feedback_topic': '/parkur3/fcu_feedback',
            'mavlink_source_topic': '/uas1/mavlink_source',
            'target_sysid': 1,
            'target_compid': 1,
            'ekf_status_topic': '/parkur3/ekf_status',
            'gps_position_timeout_s': 1.0,
            'gps_fix_timeout_s': 1.0,
            'ekf_status_timeout_s': 1.0,
            'gps_max_eph': 1.5,
            'gps_eph_uere_m': 1.0,
            'gps_max_horizontal_accuracy_m': 0.75,
            'gps_position_jump_m': 5.0,
            'gps_ekf_outdoor_validated': False,
            'imu_timeout_s': 1.0,
            'velocity_timeout_s': 1.5,
            'heading_timeout_s': 1.5,
            'guidance_timeout_s': 0.5,
            'local_position_timeout_s': 0.5,
            'impact_command_min_mps': 0.08,
            'impact_moving_min_mps': 0.08,
            'impact_stopped_max_mps': 0.035,
            'impact_velocity_drop_min_mps': 0.06,
            'impact_deceleration_threshold_mps2': -0.50,
            'impact_confirm_samples': 2,
            'publish_rate_hz': 5.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.imu_timeout = float(self.get_parameter('imu_timeout_s').value)
        self.velocity_timeout = float(
            self.get_parameter('velocity_timeout_s').value)
        self.heading_timeout = float(
            self.get_parameter('heading_timeout_s').value)
        self.guidance_timeout = float(
            self.get_parameter('guidance_timeout_s').value)
        self.local_position_timeout = float(
            self.get_parameter('local_position_timeout_s').value)
        self.gps_position_timeout = float(
            self.get_parameter('gps_position_timeout_s').value)
        self.gps_fix_timeout = float(self.get_parameter('gps_fix_timeout_s').value)
        self.ekf_status_timeout = float(
            self.get_parameter('ekf_status_timeout_s').value)
        self.connected = False
        self.local_body_velocity = None
        self.local_odom_velocity = None
        self.global_position_velocity = None
        self.global_position = None
        self.global_position_at = None
        self.previous_global_position = None
        self.global_position_jump_valid = True
        self.gps_quality = None
        self.gps_quality_at = None
        self.ekf_status = None
        self.ekf_status_at = None
        self.active_velocity_source = 'NONE'
        self.forward = self.yaw_rate = self.heading = None
        self.local_xy = self.longitudinal_acceleration = None
        self.forward_at = self.yaw_at = self.heading_at = None
        self.local_position_at = self.acceleration_at = None
        self.guidance_at = None
        self.guidance = None
        self.velocity_frame_id = ''
        self.imu_frame_id = ''
        self.impact_tracker = ImpactMotionEvidenceTracker(
            command_min_mps=self.get_parameter('impact_command_min_mps').value,
            moving_min_mps=self.get_parameter('impact_moving_min_mps').value,
            stopped_max_mps=self.get_parameter('impact_stopped_max_mps').value,
            velocity_drop_min_mps=self.get_parameter(
                'impact_velocity_drop_min_mps').value,
            deceleration_threshold_mps2=self.get_parameter(
                'impact_deceleration_threshold_mps2').value,
            confirm_samples=self.get_parameter('impact_confirm_samples').value)

        self.feedback_pub = self.create_publisher(
            Parkur3FcuFeedback,
            str(self.get_parameter('feedback_topic').value), COMMAND_QOS)
        self.create_subscription(
            Imu, str(self.get_parameter('imu_topic').value),
            self.on_imu, SENSOR_QOS)
        self.create_subscription(
            TwistStamped,
            str(self.get_parameter('velocity_body_topic').value),
            self.on_velocity, SENSOR_QOS)
        self.create_subscription(
            Float64, str(self.get_parameter('heading_topic').value),
            self.on_heading, SENSOR_QOS)
        self.create_subscription(
            Odometry, str(self.get_parameter('local_odom_topic').value),
            self.on_local_odom, SENSOR_QOS)
        self.create_subscription(
            MavrosState, str(self.get_parameter('mavros_state_topic').value),
            self.on_state, SENSOR_QOS)
        self.create_subscription(
            Mavlink, str(self.get_parameter('mavlink_source_topic').value),
            self.on_mavlink, SENSOR_QOS)
        self.create_subscription(
            ArduRoverEkfStatus,
            str(self.get_parameter('ekf_status_topic').value),
            self.on_ekf_status, COMMAND_QOS)
        self.create_subscription(
            Parkur3GuidanceStatus,
            str(self.get_parameter('guidance_topic').value),
            self.on_guidance, COMMAND_QOS)
        rate = max(1.0, float(
            self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate, self.publish_feedback)

    def _now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_state(self, msg):
        self.connected = bool(msg.connected)

    def on_velocity(self, msg):
        speed = extract_forward_speed(msg)
        self.local_body_velocity = VelocitySelection(
            speed, self._now_s() if speed is not None else None,
            'LOCAL_BODY', str(msg.header.frame_id))

    def on_imu(self, msg):
        self.yaw_rate = extract_yaw_rate(msg)
        self.longitudinal_acceleration = finite_float(
            msg.linear_acceleration.x)
        self.imu_frame_id = str(msg.header.frame_id)
        self.yaw_at = self._now_s() if self.yaw_rate is not None else None
        self.acceleration_at = (
            self._now_s() if self.longitudinal_acceleration is not None
            else None)

    def on_heading(self, msg):
        self.heading = normalize_heading_deg(msg.data)
        self.heading_at = self._now_s() if self.heading is not None else None

    def on_local_odom(self, msg):
        self.local_xy = extract_local_xy(msg)
        self.local_position_at = self._now_s() if self.local_xy else None
        speed = extract_odom_forward_speed(msg)
        self.local_odom_velocity = VelocitySelection(
            speed, self._now_s() if speed is not None else None,
            'LOCAL_ODOM', str(msg.child_frame_id))

    def on_mavlink(self, msg):
        if (int(msg.sysid) != int(self.get_parameter('target_sysid').value) or
                int(msg.compid) != int(self.get_parameter('target_compid').value) or
                int(msg.framing_status) != int(Mavlink.FRAMING_OK)):
            return
        if int(msg.msgid) == 33:
            sample = decode_global_position_int_fields(msg)
            if sample is None:
                return
            now_s = self._now_s()
            current = (sample.latitude_deg, sample.longitude_deg)
            self.global_position_jump_valid = gps_position_jump_valid(
                self.previous_global_position, current,
                self.get_parameter('gps_position_jump_m').value)
            self.previous_global_position = current
            self.global_position = current
            self.global_position_at = now_s
            self.global_position_velocity = VelocitySelection(
                sample.speed_mps, now_s,
                'GLOBAL_POSITION_INT', 'NED_GROUND_SPEED')
        elif int(msg.msgid) == 24:
            quality = decode_gps_raw_int(
                msg, self.get_parameter('gps_eph_uere_m').value)
            if quality is not None:
                self.gps_quality = quality
                self.gps_quality_at = self._now_s()

    def on_ekf_status(self, msg):
        self.ekf_status = msg
        self.ekf_status_at = self._now_s()

    def on_guidance(self, msg):
        desired = (
            finite_float(msg.proposed_linear_speed),
            finite_float(msg.proposed_yaw_rate))
        self.guidance = desired if None not in desired else None
        self.guidance_at = self._now_s() if self.guidance is not None else None

    @staticmethod
    def _age_ms(age_s):
        return float(age_s * 1000.0) if math.isfinite(age_s) else -1.0

    def publish_feedback(self):
        now_s = self._now_s()
        selected = select_velocity(
            now_s, self.velocity_timeout, self.local_body_velocity,
            self.local_odom_velocity, self.global_position_velocity)
        source_changed = selected.source != self.active_velocity_source
        if source_changed:
            self.impact_tracker.reset()
            self.active_velocity_source = selected.source
        self.forward = selected.speed_mps
        self.forward_at = selected.received_at_s
        self.velocity_frame_id = selected.frame_id
        forward_valid, forward_age = sample_fresh(
            self.forward_at, now_s, self.velocity_timeout)
        # One diagnostic cycle of invalid feedback prevents a source handover
        # from appearing as a physical deceleration or impact.
        if source_changed:
            forward_valid = False
        yaw_valid, yaw_age = sample_fresh(
            self.yaw_at, now_s, self.imu_timeout)
        heading_valid, heading_age = sample_fresh(
            self.heading_at, now_s, self.heading_timeout)
        guidance_valid, guidance_age = sample_fresh(
            self.guidance_at, now_s, self.guidance_timeout)
        local_valid, local_age = sample_fresh(
            self.local_position_at, now_s, self.local_position_timeout)
        gps_fix_fresh, _ = sample_fresh(
            self.gps_quality_at, now_s, self.gps_fix_timeout)
        global_fresh, global_age = sample_fresh(
            self.global_position_at, now_s, self.gps_position_timeout)
        ekf_transport_fresh, _ = sample_fresh(
            self.ekf_status_at, now_s, self.ekf_status_timeout)
        gps_valid = bool(
            self.global_position_jump_valid and
            gps_position_quality_valid(
                self.gps_quality,
                self.ekf_status if ekf_transport_fresh else None,
                gps_fix_fresh, global_fresh,
                self.get_parameter('gps_ekf_outdoor_validated').value,
                self.get_parameter('gps_max_eph').value,
                self.get_parameter('gps_max_horizontal_accuracy_m').value))
        acceleration_valid, _ = sample_fresh(
            self.acceleration_at, now_s, self.imu_timeout)
        desired_forward = self.guidance[0] if guidance_valid and self.guidance else None
        evidence = self.impact_tracker.update(
            desired_forward,
            self.forward if forward_valid and not source_changed else None,
            self.longitudinal_acceleration
            if acceleration_valid and not source_changed else None)
        reasons = []
        for valid, reason in (
                (self.connected, 'mavros_disconnected'),
                (forward_valid, 'forward_speed_stale_or_invalid'),
                (yaw_valid, 'yaw_rate_stale_or_invalid'),
                (heading_valid, 'heading_stale_or_invalid')):
            if not valid:
                reasons.append(reason)

        msg = Parkur3FcuFeedback()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'parkur3_fcu_feedback'
        msg.mavros_connected = self.connected
        msg.forward_speed_valid = forward_valid
        msg.actual_forward_speed_mps = float(self.forward or 0.0)
        msg.forward_speed_age_ms = self._age_ms(forward_age)
        msg.velocity_frame_id = self.velocity_frame_id
        msg.velocity_source = selected.source
        msg.yaw_rate_valid = yaw_valid
        msg.actual_yaw_rate_rps = float(self.yaw_rate or 0.0)
        msg.yaw_rate_age_ms = self._age_ms(yaw_age)
        msg.imu_frame_id = self.imu_frame_id
        msg.heading_valid = heading_valid
        msg.actual_heading_deg = float(self.heading or 0.0)
        msg.heading_age_ms = self._age_ms(heading_age)
        msg.local_position_valid = local_valid
        if local_valid:
            msg.local_position_x_m = float(self.local_xy[0])
            msg.local_position_y_m = float(self.local_xy[1])
        msg.local_position_age_ms = self._age_ms(local_age)
        if local_valid:
            msg.search_position_valid = True
            msg.search_position_source = 'LOCAL_POSITION'
            msg.search_position_x_m = float(self.local_xy[0])
            msg.search_position_y_m = float(self.local_xy[1])
            msg.search_position_age_ms = self._age_ms(local_age)
            msg.search_position_horizontal_accuracy_m = 0.0
        elif gps_valid and self.global_position is not None:
            msg.search_position_valid = True
            msg.search_position_source = 'GLOBAL_POSITION_INT'
            msg.search_position_latitude_deg = self.global_position[0]
            msg.search_position_longitude_deg = self.global_position[1]
            msg.search_position_age_ms = self._age_ms(global_age)
            msg.search_position_horizontal_accuracy_m = float(
                self.gps_quality.horizontal_accuracy_m)
        else:
            msg.search_position_source = 'NONE'
            msg.search_position_age_ms = -1.0
        msg.longitudinal_acceleration_valid = acceleration_valid
        msg.longitudinal_acceleration_mps2 = float(
            self.longitudinal_acceleration or 0.0)
        msg.impact_motion_evidence = evidence.detected
        msg.impact_motion_reason = evidence.reason
        msg.feedback_fresh = bool(
            self.connected and forward_valid and yaw_valid and heading_valid)
        msg.invalid_reason = ';'.join(reasons)
        msg.guidance_fresh = guidance_valid
        msg.guidance_age_ms = self._age_ms(guidance_age)
        if self.guidance is not None:
            msg.desired_forward_mps = float(self.guidance[0])
            msg.desired_yaw_rate_rps = float(self.guidance[1])
        comparison = compare_desired_actual(
            msg.desired_forward_mps,
            self.forward if forward_valid and guidance_valid else math.nan,
            msg.desired_yaw_rate_rps,
            self.yaw_rate if yaw_valid and guidance_valid else math.nan)
        if comparison is not None:
            msg.forward_error_mps = comparison.forward_error_mps
            msg.yaw_rate_error_rps = comparison.yaw_rate_error_rps
        self.feedback_pub.publish(msg)


def main(args=None):
    run_ros_node(Parkur3FcuFeedbackNode, args=args)


if __name__ == '__main__':
    main()
