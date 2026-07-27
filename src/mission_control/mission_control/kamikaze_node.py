#!/usr/bin/env python3
"""
kamikaze_node
=============

Parkur-3 angajman mantigi. Sadece mission_manager PARKUR3'e gecince
(/kamikaze/enable SetBool True) aktiflesir.

Girdi:
  /yolo/detections   (std_msgs/String)  - zed_yolo_node ciktisi
  /iha/target_color  (TargetColor)      - angaje olunacak renk
  /mission/state     (MissionState)     - guvenlik kapisi (sadece P3'te sur)

Cikti:
  /kamikaze/status                       (KamikazeStatus)
  /mavros/setpoint_velocity/cmd_vel_unstamped (geometry_msgs/Twist)
     -> yalnizca send_velocity=True ve arac GUIDED modda ise

Karar: dogru renkteki hedefin goruntudeki merkez pikselinden goreli kerteriz
hesaplanir; arac hedefi ortalayacak sekilde yaw verip ustune surer. Hedef
kutusu goruntuyu doldurunca (yakin temas) 'engaged' isaretlenir.

NOT: zed_yolo_node tespitleri metin (String) olarak yayinliyor. Burada o metin
ayristiriliyor. Daha saglam bir entegrasyon icin ileride vision_msgs/
Detection2DArray'e gecilmesi onerilir (bkz. rapordaki oneriler).
"""

import re

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from std_msgs.msg import String
from std_srvs.srv import SetBool
from geometry_msgs.msg import Twist

from mission_interfaces.msg import TargetColor, KamikazeStatus, MissionState

from .common import Topics, Services, COMMAND_QOS, STATE_QOS


# YOLO sinif adini renge esler. Modelin sinif adlari farkliysa
# 'class_color_map' parametresinden override edilebilir.
DEFAULT_CLASS_MAP = {
    'red': TargetColor.RED, 'kirmizi': TargetColor.RED,
    'green': TargetColor.GREEN, 'yesil': TargetColor.GREEN,
    'black': TargetColor.BLACK, 'siyah': TargetColor.BLACK,
}

# "class=red, conf=0.92, bbox=(x1,y1,x2,y2), center=(cx,cy)"
DET_RE = re.compile(
    r'class=(?P<cls>[^,]+),\s*conf=(?P<conf>[0-9.]+),\s*'
    r'bbox=\((?P<x1>-?\d+),(?P<y1>-?\d+),(?P<x2>-?\d+),(?P<y2>-?\d+)\),\s*'
    r'center=\((?P<cx>-?\d+),(?P<cy>-?\d+)\)'
)


class KamikazeNode(Node):

    def __init__(self):
        super().__init__('kamikaze_node')

        self.declare_parameter('image_width', 1280)
        self.declare_parameter('image_height', 720)
        self.declare_parameter('hfov_deg', 90.0)
        self.declare_parameter('center_tolerance_frac', 0.08)   # +-%8 merkez toleransi
        self.declare_parameter('yaw_gain', 1.2)                 # rad/s per normalized error
        self.declare_parameter('approach_speed', 1.0)           # m/s
        self.declare_parameter('terminal_speed', 2.5)           # m/s (son hucum)
        self.declare_parameter('impact_area_frac', 0.45)        # kutu/goruntu oranı -> temas
        self.declare_parameter('impact_frames', 3)              # ust uste kac kare
        self.declare_parameter('min_conf', 0.35)
        self.declare_parameter('lost_target_timeout_s', 2.0)
        self.declare_parameter('send_velocity', False)          # GUVENLIK: varsayilan kapali
        self.declare_parameter('require_parkur3', True)         # sadece P3'te sur
        self.declare_parameter('setpoint_rate_hz', 10.0)        # GUIDED icin surekli akis

        self.image_width = int(self.get_parameter('image_width').value)
        self.image_height = int(self.get_parameter('image_height').value)
        self.hfov_deg = float(self.get_parameter('hfov_deg').value)
        self.center_tol = float(self.get_parameter('center_tolerance_frac').value)
        self.yaw_gain = float(self.get_parameter('yaw_gain').value)
        self.approach_speed = float(self.get_parameter('approach_speed').value)
        self.terminal_speed = float(self.get_parameter('terminal_speed').value)
        self.impact_area_frac = float(self.get_parameter('impact_area_frac').value)
        self.impact_frames = int(self.get_parameter('impact_frames').value)
        self.min_conf = float(self.get_parameter('min_conf').value)
        self.lost_timeout = float(self.get_parameter('lost_target_timeout_s').value)
        self.send_velocity = bool(self.get_parameter('send_velocity').value)
        self.require_parkur3 = bool(self.get_parameter('require_parkur3').value)
        self.setpoint_rate = float(self.get_parameter('setpoint_rate_hz').value)

        self.class_map = dict(DEFAULT_CLASS_MAP)

        # Durum
        self.enabled = False
        self.in_parkur3 = False
        self.target_color = TargetColor.UNKNOWN
        self.engaged = False
        self._impact_counter = 0
        self._last_seen_time = None
        self._last_twist = Twist()   # GUIDED icin son hesaplanan komut (surekli akar)

        cb = MutuallyExclusiveCallbackGroup()

        self.status_pub = self.create_publisher(
            KamikazeStatus, Topics.KAMIKAZE_STATUS, COMMAND_QOS
        )
        self.vel_pub = self.create_publisher(
            Twist, Topics.MAVROS_SETPOINT_VEL, COMMAND_QOS
        )

        self.create_subscription(
            String, Topics.YOLO_DETECTIONS, self.on_detections, COMMAND_QOS,
            callback_group=cb
        )
        self.create_subscription(
            TargetColor, Topics.IHA_TARGET_COLOR, self.on_target_color, STATE_QOS,
            callback_group=cb
        )
        self.create_subscription(
            MissionState, Topics.MISSION_STATE, self.on_mission_state, STATE_QOS,
            callback_group=cb
        )

        self.create_service(
            SetBool, Services.KAMIKAZE_ENABLE, self.srv_enable,
            callback_group=cb
        )

        # GUIDED icin sabit hizda setpoint akisi (ArduPilot surekli komut bekler).
        # Ayrica hedef kaybolursa dur emniyeti burada.
        period = 1.0 / max(1.0, self.setpoint_rate)
        self.create_timer(period, self.setpoint_loop, callback_group=cb)

        self.get_logger().info(
            f'kamikaze_node basladi. send_velocity={self.send_velocity} '
            f'(guvenlik icin varsayilan kapali)'
        )

    # ------------------------------------------------------------------
    def srv_enable(self, request, response):
        self.enabled = bool(request.data)
        if not self.enabled:
            self._publish_stop()
        self.get_logger().info(f'Kamikaze {"ACIK" if self.enabled else "KAPALI"}')
        response.success = True
        response.message = f'kamikaze enabled={self.enabled}'
        return response

    def on_target_color(self, msg: TargetColor):
        self.target_color = msg.color

    def on_mission_state(self, msg: MissionState):
        self.in_parkur3 = (msg.state == MissionState.STATE_PARKUR3)

    def _active(self) -> bool:
        if not self.enabled:
            return False
        if self.require_parkur3 and not self.in_parkur3:
            return False
        if self.target_color == TargetColor.UNKNOWN:
            return False
        return True

    # ------------------------------------------------------------------
    def on_detections(self, msg: String):
        if not self._active():
            return
        if self.engaged:
            return

        best = self._select_target(msg.data)
        now = self.get_clock().now()

        if best is None:
            self._publish_status(locked=False, bearing=0.0, err=0.0,
                                 area_frac=0.0, phase=KamikazeStatus.PHASE_SEARCH)
            return

        self._last_seen_time = now
        cx, area_frac, conf = best

        # Goreli kerteriz: merkezden sapma -> aci
        err_px = cx - (self.image_width / 2.0)
        err_norm = err_px / (self.image_width / 2.0)   # -1..+1 (sag +)
        bearing_deg = -err_norm * (self.hfov_deg / 2.0)  # sol +, sag -

        centered = abs(err_norm) <= self.center_tol

        # Temas tespiti (heuristik): hedef kutusu goruntuyu doldurdu.
        if area_frac >= self.impact_area_frac and centered:
            self._impact_counter += 1
        else:
            self._impact_counter = 0

        if self._impact_counter >= self.impact_frames:
            self.engaged = True
            self._publish_stop()
            self._publish_status(locked=True, bearing=bearing_deg, err=err_px,
                                 area_frac=area_frac, phase=KamikazeStatus.PHASE_IMPACT,
                                 engaged=True)
            self.get_logger().warn('ANGAJMAN: hedefe temas (heuristik). Motor kesildi.')
            return

        # Faz secimi
        if area_frac >= self.impact_area_frac * 0.6 and centered:
            phase = KamikazeStatus.PHASE_TERMINAL
            speed = self.terminal_speed
        else:
            phase = KamikazeStatus.PHASE_APPROACH
            speed = self.approach_speed

        # Hiz komutunu hesapla ve sakla. Fiziksel yayin setpoint_loop'ta sabit
        # hizda yapilir (GUIDED surekli akis ister). send_velocity=false ise
        # setpoint_loop hicbir sey yayinlamaz -> sadece karar/durum uretilir.
        twist = Twist()
        twist.linear.x = float(speed)
        twist.angular.z = float(-err_norm * self.yaw_gain)  # hedefe don
        self._last_twist = twist

        self._publish_status(locked=True, bearing=bearing_deg, err=err_px,
                             area_frac=area_frac, phase=phase)

    def _select_target(self, text: str):
        """Dogru renkteki en yakin (en buyuk kutu) hedefi sec."""
        best = None
        best_area = 0.0
        for m in DET_RE.finditer(text):
            cls = m.group('cls').strip().lower()
            conf = float(m.group('conf'))
            if conf < self.min_conf:
                continue
            color = self.class_map.get(cls)
            if color != self.target_color:
                continue
            x1, y1, x2, y2 = (int(m.group('x1')), int(m.group('y1')),
                              int(m.group('x2')), int(m.group('y2')))
            cx = int(m.group('cx'))
            box_area = max(0, (x2 - x1)) * max(0, (y2 - y1))
            area_frac = box_area / float(self.image_width * self.image_height)
            if box_area > best_area:
                best_area = box_area
                best = (cx, area_frac, conf)
        return best

    # ------------------------------------------------------------------
    def setpoint_loop(self):
        """GUIDED icin sabit hizda setpoint akisi + hedef kayip emniyeti.

        - Aktif degil / angaje olundu -> hicbir sey yayinlama (arac holdlar).
        - send_velocity kapali -> hicbir sey yayinlama (sadece karar modu).
        - Hedef son 'lost_timeout' icinde gorulduyse son komutu akit.
        - Gorulmediyse sifir hiz akit (guvenli dur, GUIDED akisini surdur).
        """
        if not self._active() or self.engaged or not self.send_velocity:
            return
        if self._last_seen_time is not None:
            elapsed = (self.get_clock().now() - self._last_seen_time).nanoseconds / 1e9
        else:
            elapsed = float('inf')
        if elapsed <= self.lost_timeout:
            self.vel_pub.publish(self._last_twist)   # son hedef komutunu surdur
        else:
            self.vel_pub.publish(Twist())            # hedef yok -> sifir hiz

    def _publish_stop(self):
        if self.send_velocity:
            self.vel_pub.publish(Twist())  # tum sifir

    def _publish_status(self, locked, bearing, err, area_frac, phase, engaged=False):
        msg = KamikazeStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'kamikaze'
        msg.target_locked = locked
        msg.target_color = self.target_color
        msg.bearing_deg = float(bearing)
        msg.image_center_error = float(err)
        msg.distance_m = -1.0
        msg.phase = phase
        msg.engaged = engaged
        msg.info = f'area_frac={area_frac:.2f}'
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = KamikazeNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
