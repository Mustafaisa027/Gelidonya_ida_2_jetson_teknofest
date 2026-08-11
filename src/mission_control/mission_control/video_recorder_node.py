#!/usr/bin/env python3
"""
video_recorder_node — Sartname "Dosya 1" ve "Dosya 3"
======================================================

Dosya 1: Islenmis kamera verisi
  - En az 1 Hz, mp4
  - Her frame zaman etiketli
  - Tespit/takip sonucu obje cerceveleri + sinif bilgileri gorunur
  Kaynak: /yolo/annotated_image (zed_yolo_node zaten bbox+sinif cizer)
  Cikti:  <out_dir>/dosya1_kamera_<ts>.mp4

Dosya 3: Parkur-2 WP4 -> WP5 lokal engel haritasi
  - En az 1 Hz, mp4, zaman etiketli
  Kaynak: /zed_obstacle_map/grid (OccupancyGrid)
  Cikti:  <out_dir>/dosya3_engel_haritasi_parkur2_wp4_wp5_<ts>.mp4

Tasarim: mp4 kodlama pahalidir; ROS callback'inde yapilirsa executor bloklanir
ve sensor callback'leri gecikir (ros2-robotics: blocking-callback). Bu yuzden
her kayit icin sinirli boyutlu bir kuyruk + ayri yazici thread kullanilir.
Kuyruk dolarsa en eski kare atilir (kayit surekliligi > her karenin garantisi).
"""

import os
import queue
import threading
from datetime import datetime

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from sensor_msgs.msg import Image
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool
from cv_bridge import CvBridge

from mission_interfaces.msg import MissionState

from .common import Topics, SENSOR_QOS, COMMAND_QOS, STATE_QOS


class VideoWriterWorker:
    """Kuyruktan kare alip mp4'e yazan arka plan isci."""

    def __init__(self, path, fps, logger, queue_size=30):
        self.path = path
        self.fps = fps
        self.logger = logger
        self.q = queue.Queue(maxsize=queue_size)
        self.writer = None
        self.size = None
        self.frames_written = 0
        self.frames_dropped = 0
        self._accepting = True
        self._state_lock = threading.Lock()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def submit(self, frame):
        """Callback'ten cagrilir; asla bloklamaz."""
        with self._state_lock:
            if not self._accepting:
                return False
        try:
            self.q.put_nowait(frame)
        except queue.Full:
            # En eskiyi at, yenisini koy (canli kayit onceligi)
            try:
                self.q.get_nowait()
                self.q.put_nowait(frame)
            except queue.Empty:
                pass
            self.frames_dropped += 1
        return True

    def _loop(self):
        try:
            while True:
                frame = self.q.get()
                if frame is None:
                    break
                self._write(frame)
        finally:
            if self.writer is not None:
                self.writer.release()
                self.logger.info(
                    f'Kayit kapandi: {self.path} '
                    f'({self.frames_written} kare, '
                    f'{self.frames_dropped} atlandi)')

    def _write(self, frame):
        if self.writer is None:
            h, w = frame.shape[:2]
            self.size = (w, h)
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            self.writer = cv2.VideoWriter(self.path, fourcc, self.fps, self.size)
            if not self.writer.isOpened():
                self.logger.error(f'VideoWriter acilamadi: {self.path}')
                self.writer = None
                return
            self.logger.info(f'Kayit basladi: {self.path} ({w}x{h} @ {self.fps} fps)')

        # Boyut degisirse yeniden olceklendir (writer tek boyut kabul eder)
        if (frame.shape[1], frame.shape[0]) != self.size:
            frame = cv2.resize(frame, self.size)

        self.writer.write(frame)
        self.frames_written += 1

    def close(self):
        """Yeni kareyi kes, kuyruktakileri yaz ve MP4'u finalize et."""
        with self._state_lock:
            if not self._accepting:
                return
            self._accepting = False
        # Sentinel kuyruktaki mevcut karelerden sonra islenir. Kuyruk doluysa
        # yer acilana kadar beklemek callback thread'inde kisa ve sinirlidir.
        self.q.put(None)
        self._thread.join(timeout=5.0)
        if self._thread.is_alive():
            self.logger.error(
                f'Video writer 5 s icinde kapanmadi: {self.path}')

    @property
    def is_open(self):
        return self.writer is not None and self.writer.isOpened()


def map_recording_window_open(state, last_reached_wp):
    """WP4 reached sonrasi PARKUR2 penceresi; WP5 kesin kapatir."""
    return (
        state == MissionState.STATE_PARKUR2 and
        4 <= int(last_reached_wp) < 5
    )


def grid_stamp_is_new(last_stamp_ns, stamp):
    """Ayni zaman damgali gecikmis grid'in yeniden yazilmasini engelle."""
    stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    # Bazi test/sim publisher'lari sifir stamp kullanir; onlar callback basina
    # yeni veri kabul edilir. Canli ZED haritasi sifir olmayan stamp uretir.
    if stamp_ns == 0:
        return True, last_stamp_ns
    return stamp_ns != last_stamp_ns, stamp_ns


def stamp_frame(frame, text):
    """Sol ust koseye okunakli zaman etiketi basar (siyah zemin + beyaz yazi)."""
    cv2.rectangle(frame, (0, 0), (max(320, 9 * len(text)), 28), (0, 0, 0), -1)
    cv2.putText(frame, text, (6, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return frame


class VideoRecorderNode(Node):

    def __init__(self):
        super().__init__('video_recorder_node')

        self.declare_parameter('out_dir', os.path.expanduser('~/gelidonya_logs'))
        self.declare_parameter('fps', 10.0)          # sartname min 1 Hz
        self.declare_parameter('record_camera', True)
        self.declare_parameter('record_map', True)
        self.declare_parameter('map_pixels', 480)    # harita videosu kenar uzunlugu
        self.declare_parameter('queue_size', 30)
        self.declare_parameter('gate_map_recording_to_parkur2', True)
        self.declare_parameter('map_stale_timeout_s', 3.0)
        self.declare_parameter(
            'map_recording_status_topic',
            '/recording/parkur2_obstacle_map_video_active')

        self.out_dir = os.path.expanduser(str(self.get_parameter('out_dir').value))
        self.fps = max(1.0, float(self.get_parameter('fps').value))
        record_camera = bool(self.get_parameter('record_camera').value)
        self.record_map = bool(self.get_parameter('record_map').value)
        self.map_pixels = int(self.get_parameter('map_pixels').value)
        self.qsize = int(self.get_parameter('queue_size').value)
        self.gate_map_recording = bool(
            self.get_parameter('gate_map_recording_to_parkur2').value)
        self.map_stale_timeout_s = max(
            0.1, float(self.get_parameter('map_stale_timeout_s').value))
        status_topic = str(
            self.get_parameter('map_recording_status_topic').value)

        os.makedirs(self.out_dir, exist_ok=True)
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')

        self.bridge = CvBridge()
        cb = MutuallyExclusiveCallbackGroup()

        self.cam_worker = None
        self.map_worker = None

        if record_camera:
            self.cam_worker = VideoWriterWorker(
                os.path.join(self.out_dir, f'dosya1_kamera_{ts}.mp4'),
                self.fps, self.get_logger(), self.qsize)
            self.create_subscription(
                Image, Topics.YOLO_ANNOTATED, self.on_image,
                SENSOR_QOS, callback_group=cb)

        self._map_window_open = not self.gate_map_recording
        self._map_window_open_time = self.get_clock().now()
        self._last_map_time = None
        self._last_map_stamp_ns = None
        self._map_stale_warned = False
        self.map_status_pub = self.create_publisher(Bool, status_topic, STATE_QOS)

        if self.record_map:
            self.create_subscription(
                OccupancyGrid, Topics.OBSTACLE_GRID, self.on_grid,
                COMMAND_QOS, callback_group=cb)
            self.create_subscription(
                MissionState, Topics.MISSION_STATE, self.on_mission_state,
                STATE_QOS, callback_group=cb)
            self.create_timer(0.5, self._map_health_timer, callback_group=cb)

        self._publish_map_status()

        self.get_logger().info(
            f'video_recorder basladi. kamera={record_camera} harita={self.record_map} '
            f'fps={self.fps:.0f} -> {self.out_dir}'
        )

    # ------------------------------------------------------------------
    def _now_text(self):
        return datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]

    def on_image(self, msg: Image):
        """Dosya 1 — YOLO'nun bbox+sinif cizdigi kare, uzerine zaman etiketi."""
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # cv_bridge cesitli hata tipleri firlatir
            self.get_logger().error(f'cv_bridge hatasi: {e}')
            return
        frame = stamp_frame(frame.copy(), f'IDA {self._now_text()}')
        self.cam_worker.submit(frame)

    def on_grid(self, msg: OccupancyGrid):
        """Dosya 3 — OccupancyGrid'i gorsellestirip zaman etiketiyle yaz."""
        if not self.record_map or not self._map_window_open:
            return

        w, h = msg.info.width, msg.info.height
        if w == 0 or h == 0:
            return

        is_new, stamp_ns = grid_stamp_is_new(
            self._last_map_stamp_ns, msg.header.stamp)
        if not is_new:
            return
        self._last_map_stamp_ns = stamp_ns

        self._last_map_time = self.get_clock().now()
        self._map_stale_warned = False

        if self.map_worker is None:
            ts = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            path = os.path.join(
                self.out_dir,
                f'dosya3_engel_haritasi_parkur2_wp4_wp5_{ts}.mp4')
            self.map_worker = VideoWriterWorker(
                path, self.fps, self.get_logger(), self.qsize)
            self.get_logger().info(
                'PARKUR2 WP4->WP5 obstacle map video STARTED')

        data = np.array(msg.data, dtype=np.int8).reshape(h, w)

        # Renklendirme: bilinmiyor(-1)=gri, bos(0)=koyu, dolu(100)=kirmizi
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[data < 0] = (60, 60, 60)
        img[data == 0] = (20, 20, 20)
        img[data > 50] = (0, 0, 220)

        # Harita alt-ortada arac konumu: goruntuyu dik cevir (x ileri = yukari)
        img = cv2.flip(img, 0)
        img = cv2.resize(img, (self.map_pixels, self.map_pixels),
                         interpolation=cv2.INTER_NEAREST)

        # Arac isareti (alt orta) + olcek bilgisi
        cx, cy = self.map_pixels // 2, self.map_pixels - 6
        cv2.circle(img, (cx, cy), 5, (0, 255, 255), -1)
        res_text = f'{msg.info.resolution:.2f} m/hucre  {w}x{h}'
        cv2.putText(img, res_text, (6, self.map_pixels - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1, cv2.LINE_AA)

        img = stamp_frame(img, f'ENGEL HARITASI {self._now_text()}')
        self.map_worker.submit(img)

    def on_mission_state(self, msg: MissionState):
        if not self.gate_map_recording:
            return
        should_open = map_recording_window_open(
            msg.state, msg.last_reached_wp)
        if should_open == self._map_window_open:
            return
        self._map_window_open = should_open
        if should_open:
            self._map_window_open_time = self.get_clock().now()
            self._last_map_time = None
            self._last_map_stamp_ns = None
            self._map_stale_warned = False
            self._publish_map_status()
        else:
            self._stop_map_recording()

    def _stop_map_recording(self):
        worker = self.map_worker
        self.map_worker = None
        if worker is not None:
            worker.close()
            self.get_logger().info(
                'PARKUR2 WP4->WP5 obstacle map video STOPPED')
        self._last_map_time = None
        self._last_map_stamp_ns = None
        self._map_stale_warned = False
        self._publish_map_status()

    def _map_health_timer(self):
        if not self.record_map or not self._map_window_open:
            self._publish_map_status()
            return
        reference = self._last_map_time or self._map_window_open_time
        age = (self.get_clock().now() - reference).nanoseconds / 1e9
        if age > self.map_stale_timeout_s and not self._map_stale_warned:
            self._map_stale_warned = True
            self.get_logger().warn(
                'PARKUR2 obstacle map stale; no frame written')
        self._publish_map_status()

    def _publish_map_status(self):
        msg = Bool()
        msg.data = bool(
            self.record_map and self._map_window_open and
            self.map_worker is not None and self.map_worker.is_open)
        self.map_status_pub.publish(msg)

    # ------------------------------------------------------------------
    def destroy_node(self):
        self._map_window_open = False
        self._stop_map_recording()
        if self.cam_worker is not None:
            self.cam_worker.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VideoRecorderNode()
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
