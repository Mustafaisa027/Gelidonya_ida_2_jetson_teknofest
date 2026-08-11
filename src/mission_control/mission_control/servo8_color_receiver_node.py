#!/usr/bin/env python3
"""FC renk servo cikisini renk koduna ceviren salt-okunur MAVROS alicisi.

Giris : /mavros/rc/out (mavros_msgs/RCOut), SERVO8 / channels[7]
Cikis : /servo8/target_color (mission_interfaces/TargetColor)
        /servo8/status       (mission_interfaces/Servo8ColorStatus)

Bu dugum RC override, DO_SET_SERVO, servo PWM veya hareket komutu YAYINLAMAZ.
Mission Planner/Pixhawk tarafindan uretilen servo cikisini yalnizca okur.
"""

import rclpy
from rclpy.node import Node

from mavros_msgs.msg import RCOut
from mission_interfaces.msg import Servo8ColorStatus, TargetColor

from .common import SENSOR_QOS, STATE_QOS


COLOR_NAMES = {
    TargetColor.UNKNOWN: 'unknown',
    TargetColor.RED: 'red',
    TargetColor.BLACK: 'black',
    TargetColor.GREEN: 'green',
}


class Servo8ColorReceiverNode(Node):

    def __init__(self):
        super().__init__('servo8_color_receiver_node')

        self.declare_parameter('rc_out_topic', '/mavros/rc/out')
        self.declare_parameter('channel_index', 7)
        self.declare_parameter('red_pwm_min', 1050)
        self.declare_parameter('red_pwm_max', 1200)
        self.declare_parameter('black_pwm_min', 1400)
        self.declare_parameter('black_pwm_max', 1600)
        self.declare_parameter('green_pwm_min', 1800)
        self.declare_parameter('green_pwm_max', 2000)
        self.declare_parameter('timeout_s', 5.0)
        self.declare_parameter('debounce_samples', 3)
        self.declare_parameter('hysteresis_pwm', 20)
        self.declare_parameter('diagnostic_rate_hz', 5.0)

        self.rc_out_topic = str(self.get_parameter('rc_out_topic').value)
        self.channel_index = int(self.get_parameter('channel_index').value)
        self.timeout_s = max(
            0.05, float(self.get_parameter('timeout_s').value))
        self.debounce_samples = max(
            1, int(self.get_parameter('debounce_samples').value))
        self.hysteresis_pwm = max(
            0, int(self.get_parameter('hysteresis_pwm').value))
        diagnostic_rate = max(
            1.0, float(self.get_parameter('diagnostic_rate_hz').value))

        self.ranges = {
            TargetColor.RED: (
                int(self.get_parameter('red_pwm_min').value),
                int(self.get_parameter('red_pwm_max').value),
            ),
            TargetColor.BLACK: (
                int(self.get_parameter('black_pwm_min').value),
                int(self.get_parameter('black_pwm_max').value),
            ),
            TargetColor.GREEN: (
                int(self.get_parameter('green_pwm_min').value),
                int(self.get_parameter('green_pwm_max').value),
            ),
        }
        self._validate_parameters()

        self.last_message_time = None
        self.servo8_pwm = 0
        self.raw_color = TargetColor.UNKNOWN
        self.stable_color = TargetColor.UNKNOWN
        self.candidate_color = TargetColor.UNKNOWN
        self.candidate_count = 0
        self.channel_available = False
        self.timed_out = True

        # IHA alicisinin /iha/target_color cikisiyla bilerek ayridir. Kaynak
        # arbitraji sonraki asamada yapilana kadar iki hat cakisma yapmaz.
        self.color_pub = self.create_publisher(
            TargetColor, '/servo8/target_color', STATE_QOS)
        self.status_pub = self.create_publisher(
            Servo8ColorStatus, '/servo8/status', STATE_QOS)
        self.create_subscription(
            RCOut, self.rc_out_topic, self.on_rc_out, SENSOR_QOS)
        self.create_timer(1.0 / diagnostic_rate, self.watchdog_loop)

        self.get_logger().info(
            f'Servo 8 renk alicisi basladi: {self.rc_out_topic} '
            f'SERVO8 / channels[{self.channel_index}] kullaniliyor '
            '(salt-okunur)')

    def _validate_parameters(self):
        if self.channel_index < 0:
            raise ValueError('channel_index negatif olamaz')
        ordered = sorted(
            (low, high, color) for color, (low, high) in self.ranges.items())
        for low, high, _color in ordered:
            if low > high:
                raise ValueError('PWM alt siniri ust sinirdan buyuk olamaz')
        for previous, current in zip(ordered, ordered[1:]):
            if previous[1] >= current[0]:
                raise ValueError('PWM renk araliklari birbiriyle cakismamali')

    def decode_pwm(self, pwm: int) -> int:
        """PWM'i cozer; mevcut karar cevresinde hysteresis uygular."""
        if self.stable_color != TargetColor.UNKNOWN:
            low, high = self.ranges[self.stable_color]
            if low - self.hysteresis_pwm <= pwm <= high + self.hysteresis_pwm:
                return self.stable_color
        for color, (low, high) in self.ranges.items():
            if low <= pwm <= high:
                return color
        return TargetColor.UNKNOWN

    def on_rc_out(self, msg: RCOut):
        self.last_message_time = self.get_clock().now()
        self.timed_out = False

        if len(msg.channels) <= self.channel_index:
            self.channel_available = False
            self.servo8_pwm = 0
            self.raw_color = TargetColor.UNKNOWN
            self._update_candidate(TargetColor.UNKNOWN)
            self._publish_status('channel_missing')
            return

        self.channel_available = True
        self.servo8_pwm = int(msg.channels[self.channel_index])
        self.raw_color = self.decode_pwm(self.servo8_pwm)
        changed = self._update_candidate(self.raw_color)
        if changed:
            self._publish_target_color()
        status = 'ok' if self._is_stable_valid() else (
            'pwm_unknown' if self.raw_color == TargetColor.UNKNOWN
            else 'debouncing')
        self._publish_status(status)

    def _update_candidate(self, color: int) -> bool:
        if color != self.candidate_color:
            self.candidate_color = color
            self.candidate_count = 1
        else:
            self.candidate_count += 1

        if self.candidate_count < self.debounce_samples:
            return False
        if color == self.stable_color:
            return False

        old_color = self.stable_color
        self.stable_color = color
        self.get_logger().info(
            f'Servo 8 renk degisimi: {COLOR_NAMES[old_color]} -> '
            f'{COLOR_NAMES[color]} (pwm={self.servo8_pwm})')
        return True

    def watchdog_loop(self):
        if self.last_message_time is None:
            self._publish_status('no_data')
            return

        if self._message_age_ms() > self.timeout_s * 1000.0:
            if not self.timed_out:
                self.timed_out = True
                self.channel_available = False
                self.raw_color = TargetColor.UNKNOWN
                self.candidate_color = TargetColor.UNKNOWN
                self.candidate_count = 0
                if self.stable_color != TargetColor.UNKNOWN:
                    old_color = self.stable_color
                    self.stable_color = TargetColor.UNKNOWN
                    self.get_logger().warn(
                        f'Servo 8 zaman asimi: {COLOR_NAMES[old_color]} '
                        '-> unknown')
                    self._publish_target_color()
            self._publish_status('timeout')
            return

        status = 'ok' if self._is_stable_valid() else (
            'pwm_unknown' if self.raw_color == TargetColor.UNKNOWN
            else 'debouncing')
        self._publish_status(status)

    def _message_age_ms(self) -> float:
        if self.last_message_time is None:
            return -1.0
        return max(0.0, (
            self.get_clock().now() - self.last_message_time
        ).nanoseconds / 1e6)

    def _is_stable_valid(self) -> bool:
        return (
            not self.timed_out and self.channel_available and
            self.raw_color != TargetColor.UNKNOWN and
            self.stable_color == self.raw_color and
            self.candidate_count >= self.debounce_samples
        )

    def _publish_target_color(self):
        msg = TargetColor()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'servo8'
        msg.color = self.stable_color
        msg.color_name = COLOR_NAMES[self.stable_color]
        msg.ral_code = {
            TargetColor.RED: 'RAL 3026',
            TargetColor.BLACK: 'RAL 9005',
            TargetColor.GREEN: 'RAL 6037',
        }.get(self.stable_color, '')
        msg.confidence = (
            1.0 if self.stable_color != TargetColor.UNKNOWN else 0.0)
        msg.source = 'servo8'
        self.color_pub.publish(msg)

    def _publish_status(self, status: str):
        msg = Servo8ColorStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'servo8'
        msg.servo8_pwm = self.servo8_pwm
        msg.decoded_color = self.raw_color
        msg.decoded_color_name = COLOR_NAMES[self.raw_color]
        msg.color_stable = self._is_stable_valid()
        msg.message_age_ms = float(self._message_age_ms())
        msg.valid = self._is_stable_valid()
        msg.status = status
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Servo8ColorReceiverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
