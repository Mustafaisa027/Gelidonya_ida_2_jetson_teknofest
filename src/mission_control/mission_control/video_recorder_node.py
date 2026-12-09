#!/usr/bin/env python3
"""Non-blocking onboard TEKNOFEST whole-race camera recorder."""

import os
import queue
import shutil
import subprocess
import threading
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from mavros_msgs.msg import State as MavrosState
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

from mission_interfaces.msg import MissionState, Parkur3GuidanceStatus
from .common import COMMAND_QOS, SENSOR_QOS, STATE_QOS, Topics, run_ros_node


P3_RECORD_STATES = {
    MissionState.STATE_PARKUR3_SEARCH,
    MissionState.STATE_PARKUR3_ALIGN,
    MissionState.STATE_PARKUR3_ATTACK,
    MissionState.STATE_PARKUR3_REACQUIRE,
    MissionState.STATE_PARKUR3_TERMINAL_ATTACK,
    MissionState.STATE_PARKUR3_IMPACT_CONFIRMED,
}


def recording_windows(state):
    return state == MissionState.STATE_PARKUR2, state in P3_RECORD_STATES


def map_recording_window_open(state, last_reached_wp):
    """Compatibility helper: record only WP4→WP5 inside Parkur 2."""
    return (state == MissionState.STATE_PARKUR2 and
            4 <= int(last_reached_wp) < 5)


def grid_stamp_is_new(last_stamp_ns, stamp):
    stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    if stamp_ns == 0:
        return True, last_stamp_ns
    return stamp_ns != last_stamp_ns, stamp_ns


def unique_session_dir(root, stamp=None):
    stamp = stamp or datetime.now().strftime('%Y%m%d_%H%M%S')
    candidate = os.path.join(root, stamp)
    suffix = 1
    while os.path.exists(candidate):
        candidate = os.path.join(root, f'{stamp}_{suffix:02d}')
        suffix += 1
    os.makedirs(candidate, exist_ok=False)
    return candidate


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def source_stamp_text(stamp):
    value = stamp_ns(stamp)
    if value <= 0:
        return 'ISO=UNAVAILABLE  ROS=0.000000000'
    iso = datetime.fromtimestamp(
        value / 1e9).astimezone().isoformat(timespec='milliseconds')
    return f'ISO {iso}  ROS {stamp.sec}.{stamp.nanosec:09d}'


def overlay_frame(frame, lines):
    """Burn readable evidence into pixels; returns frame for offline tests."""
    line_height = 22
    panel_height = 10 + line_height * len(lines)
    cv2.rectangle(frame, (0, 0), (frame.shape[1], panel_height),
                  (0, 0, 0), -1)
    for index, line in enumerate(lines):
        cv2.putText(frame, str(line), (8, 20 + line_height * index),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1,
                    cv2.LINE_AA)
    return frame


def sample_due(last_ns, current_ns, fps):
    """Rate-limit by source time; tolerate clocks resetting between bags."""
    if last_ns is None or current_ns <= 0 or current_ns < last_ns:
        return True
    return current_ns - last_ns >= round(1e9 / max(1.0, float(fps)))


SESSION_IDLE = 'IDLE'
SESSION_RECORDING = 'RECORDING'
SESSION_FINALIZED = 'FINALIZED'

TERMINAL_STATES = {
    MissionState.STATE_DONE,
    MissionState.STATE_DONE_HOLD,
    MissionState.STATE_EMERGENCY,
    MissionState.STATE_PARKUR3_ABORT,
}


class RaceSession:
    """Gate attempts; a terminal state must pass BOOT/READY before restart."""

    def __init__(self):
        self.phase = SESSION_IDLE
        self.reset_armed = False

    def update(self, mission_state):
        if (self.phase == SESSION_IDLE and
                mission_state == MissionState.STATE_PARKUR1):
            self.phase = SESSION_RECORDING
            return 'START'
        if (self.phase == SESSION_RECORDING and
                mission_state in TERMINAL_STATES):
            self.phase = SESSION_FINALIZED
            self.reset_armed = False
            return 'FINALIZE'
        if (self.phase == SESSION_FINALIZED and
                mission_state in (MissionState.STATE_BOOT,
                                  MissionState.STATE_READY)):
            self.reset_armed = True
            return None
        if (self.phase == SESSION_FINALIZED and self.reset_armed and
                mission_state == MissionState.STATE_PARKUR1):
            self.phase = SESSION_RECORDING
            self.reset_armed = False
            return 'START'
        if (self.phase == SESSION_FINALIZED and
                mission_state not in (MissionState.STATE_BOOT,
                                      MissionState.STATE_READY)):
            self.reset_armed = False
        return None


class Mp4Worker:
    """Bounded queue feeding a crash-readable, atomically committed MP4."""

    def __init__(self, path, fps, width, height, max_queue, min_free_gb,
                 logger, codec='libx264', media_type='video'):
        self.final_path = path
        stem, extension = os.path.splitext(path)
        self.path = f'{stem}.inprogress{extension}'
        self.directory = os.path.dirname(self.path)
        self.media_type = media_type
        self.fps = float(fps)
        self.width = int(width)
        self.height = int(height)
        self.min_free_gb = float(min_free_gb)
        self.logger = logger
        self.codec = codec
        self.queue = queue.Queue(maxsize=max(1, int(max_queue)))
        self.accepting = True
        self.failed = False
        self.frames_dropped = 0
        self.frames_written = 0
        self.process = None
        self._close_lock = threading.Lock()
        self._close_requested = threading.Event()
        self._stdin_closed = False
        self.committed = False
        self.returncode = None
        os.makedirs(self.directory, exist_ok=True)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        self.logger.info(
            f'RECORDING_STARTED type={self.media_type} path={self.path}')

    def submit(self, frame):
        with self._close_lock:
            if not self.accepting or self.failed:
                return False
            try:
                self.queue.put_nowait(frame.copy())
                return True
            except queue.Full:
                self.frames_dropped += 1
                # Never back-pressure perception/control; retain newest data.
                try:
                    self.queue.get_nowait()
                    self.queue.put_nowait(frame.copy())
                    return True
                except (queue.Empty, queue.Full):
                    return False

    def _command(self):
        return [
            'ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin',
            '-f', 'rawvideo', '-pix_fmt', 'bgr24',
            '-s', f'{self.width}x{self.height}', '-r', str(self.fps),
            '-i', '-', '-an', '-c:v', self.codec, '-preset', 'veryfast',
            '-tune', 'zerolatency',
            '-pix_fmt', 'yuv420p', '-g', str(max(1, round(self.fps))),
            '-movflags', '+empty_moov+frag_keyframe+default_base_moof',
            '-frag_duration', '1000000', '-flush_packets', '1',
            '-y', self.path]

    def _close_stdin_once(self):
        with self._close_lock:
            if self._stdin_closed:
                return False
            self._stdin_closed = True
            stream = self.process.stdin if self.process is not None else None
        if stream is not None:
            try:
                stream.close()
            except OSError:
                pass
        self.logger.info('FFMPEG_STDIN_CLOSED')
        return True

    def _fsync_file(self, path):
        fd = os.open(path, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def _verify_and_commit(self):
        probe = subprocess.run(
            ['ffprobe', '-v', 'error', '-show_entries',
             'format=format_name', '-of',
             'default=noprint_wrappers=1:nokey=1', self.path],
            capture_output=True, text=True, timeout=5.0, check=False)
        if probe.returncode != 0 or 'mp4' not in probe.stdout:
            reason = (probe.stderr.strip() or
                      f'ffprobe rc={probe.returncode}')[-500:]
            raise RuntimeError(reason)
        self.logger.info(f'FFPROBE_VALID path={self.path}')
        self._fsync_file(self.path)
        if os.path.exists(self.final_path):
            raise RuntimeError(f'final path already exists: {self.final_path}')
        os.rename(self.path, self.final_path)
        self._fsync_directory()
        self.committed = True
        size = os.path.getsize(self.final_path)
        self.logger.info(
            f'MP4_FINALIZED path={self.final_path} size={size}')

    def _fsync_directory(self):
        fd = os.open(self.directory, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def _run(self):
        try:
            self.process = subprocess.Popen(
                self._command(), stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            while not (self._close_requested.is_set() and self.queue.empty()):
                try:
                    frame = self.queue.get(timeout=0.1)
                except queue.Empty:
                    continue
                free = shutil.disk_usage(self.directory).free
                if free < self.min_free_gb * 1e9:
                    self.failed = True
                    self.logger.error(
                        'Video recording stopped: minimum free disk limit')
                    break
                frame = cv2.resize(frame, (self.width, self.height))
                self.process.stdin.write(np.ascontiguousarray(frame).tobytes())
                self.frames_written += 1
        except Exception as exc:  # worker failures must never reach ROS callbacks
            self.failed = True
            self.logger.error(f'MP4_FINALIZE_FAILED reason={exc}')
        finally:
            if self.process is not None:
                self._close_stdin_once()
                try:
                    self.process.wait()
                except Exception as exc:
                    self.failed = True
                    self.logger.error(f'ffmpeg wait failed: {exc}')
                self.returncode = self.process.returncode
                self.logger.info(f'FFMPEG_EXIT rc={self.returncode}')
                if self.returncode != 0:
                    self.failed = True
                    error = self.process.stderr.read().decode(
                        errors='replace')[-500:]
                    self.logger.error(
                        f'ffmpeg exited {self.returncode}: {error}')
                elif not self.failed:
                    try:
                        self._verify_and_commit()
                    except Exception as exc:
                        self.failed = True
                        self.logger.error(
                            f'MP4_FINALIZE_FAILED reason={exc}')
            if self.failed and os.path.exists(self.path):
                self.logger.error(
                    f'INTERRUPTED_RECORDING_PRESERVED path={self.path}')
            try:
                self._fsync_directory()
            except OSError:
                pass

    def _terminate_and_reap(self, terminate_timeout=2.0, kill_timeout=2.0):
        """Bounded terminate/kill escalation; always attempt to reap child."""
        process = self.process
        if process is None:
            return True
        try:
            process.terminate()
        except OSError as exc:
            self.logger.error(f'ffmpeg terminate failed: {exc}')
        try:
            process.wait(timeout=max(0.0, float(terminate_timeout)))
            return True
        except subprocess.TimeoutExpired:
            pass
        try:
            process.kill()
        except OSError as exc:
            self.logger.error(f'ffmpeg kill failed: {exc}')
        try:
            process.wait(timeout=max(0.0, float(kill_timeout)))
            return True
        except subprocess.TimeoutExpired:
            self.logger.error('ffmpeg child could not be reaped after kill')
            return False

    def request_close(self, reason='close'):
        """Stop authority and queue finalization without blocking a callback."""
        with self._close_lock:
            if not self.accepting:
                return False
            self.accepting = False
            self._close_requested.set()
            self.logger.info(f'FINALIZE_REQUESTED reason={reason}')
            return True

    def wait_closed(self, timeout=10.0):
        self.thread.join(timeout=max(0.0, float(timeout)))
        if self.thread.is_alive():
            self.logger.error(
                f'MP4_FINALIZE_FAILED reason=timeout path={self.path}')
            if self.process is not None:
                self._terminate_and_reap()
            self.thread.join(timeout=1.0)
        return not self.thread.is_alive()

    def close(self, timeout=10.0):
        self.request_close()
        return self.wait_closed(timeout)

    @property
    def active(self):
        return self.accepting and not self.failed


# Backward-compatible import for existing offline tests/tools.
SegmentedTsWorker = Mp4Worker


def render_grid(msg, pixels, state_name, stamp_text):
    width, height = int(msg.info.width), int(msg.info.height)
    if width <= 0 or height <= 0:
        return None
    data = np.asarray(msg.data, dtype=np.int8).reshape(height, width)
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[data < 0] = (55, 55, 55)
    image[data == 0] = (15, 15, 15)
    image[data > 50] = (0, 0, 235)
    image = cv2.flip(image, 0)
    image = cv2.resize(
        image, (pixels, pixels), interpolation=cv2.INTER_NEAREST)
    origin = (pixels // 2, pixels - 16)
    cv2.circle(image, origin, 7, (0, 255, 255), -1)
    resolution = float(msg.info.resolution)
    occupied = np.argwhere(data > 50)
    nearest = 'n/a'
    if occupied.size:
        # OccupancyGrid origin is metric; report nearest real occupied cell.
        forward = ((occupied[:, 0] + 0.5) * resolution +
                   msg.info.origin.position.x)
        lateral = ((occupied[:, 1] + 0.5) * resolution +
                   msg.info.origin.position.y)
        nearest = f'{float(np.min(np.hypot(forward, lateral))):.2f}m'
    cv2.rectangle(image, (0, 0), (pixels, 70), (0, 0, 0), -1)
    cv2.putText(image, f'{state_name}  {stamp_text}', (8, 21),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)
    cv2.putText(
        image, f'RED=REAL OCCUPIED GRID  nearest={nearest}', (8, 43),
        cv2.FONT_HERSHEY_SIMPLEX, 0.40, (220, 220, 220), 1)
    cv2.putText(image, 'LOCAL METRIC GRID (NO PLANNED PATH)', (8, 62),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (220, 220, 220), 1)
    return image


def render_inactive_map(pixels, state_name, parkur, stamp_text):
    """Keep the map deliverable timeline explicit outside real P2 grids."""
    image = np.full((pixels, pixels, 3), 25, dtype=np.uint8)
    lines = [stamp_text, f'PARKUR {parkur}  {state_name}',
             'PARKUR2 OBSTACLE MAP INACTIVE']
    return overlay_frame(image, lines)


class VideoRecorderNode(Node):
    def __init__(self):
        super().__init__('video_recorder_node')
        defaults = {
            'records_dir': os.path.expanduser('~/teknofest_records'),
            'video_fps': 1.0, 'video_width': 640, 'video_height': 480,
            'video_codec': 'libx264',
            'max_queue_frames': 10, 'minimum_free_disk_gb': 1.0,
            'map_pixels': 480, 'finalize_timeout_s': 12.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.records_root = os.path.expanduser(
            str(self.get_parameter('records_dir').value))
        self.session = None
        self.fps = max(1.0, float(self.get_parameter('video_fps').value))
        self.width = int(self.get_parameter('video_width').value)
        self.height = int(self.get_parameter('video_height').value)
        self.codec = str(self.get_parameter('video_codec').value)
        self.max_queue = int(self.get_parameter('max_queue_frames').value)
        self.min_free = float(self.get_parameter('minimum_free_disk_gb').value)
        self.map_pixels = int(self.get_parameter('map_pixels').value)
        self.finalize_timeout = float(
            self.get_parameter('finalize_timeout_s').value)
        self.bridge = CvBridge()
        self.state = MissionState.STATE_BOOT
        self.parkur = 0
        self.state_name = 'BOOT'
        self.fcu_mode = 'UNKNOWN'
        self.session_gate = RaceSession()
        self.camera_worker = None
        self.map_worker = None
        self.finalizing_workers = []
        self.p3_status = None
        self.last_camera_stamp_ns = None
        self.last_map_stamp_ns = None
        self.last_annotated_receipt = None
        self.status_pub = self.create_publisher(
            Bool, '/recording/race_video_active', STATE_QOS)
        self.create_subscription(
            MissionState, Topics.MISSION_STATE, self.on_state, STATE_QOS)
        self.create_subscription(
            OccupancyGrid, Topics.OBSTACLE_GRID, self.on_grid, COMMAND_QOS)
        self.create_subscription(
            Image, Topics.ZED_IMAGE, self.on_raw_image, SENSOR_QOS)
        self.create_subscription(
            Image, Topics.HSV_ANNOTATED, self.on_hsv_image, SENSOR_QOS)
        self.create_subscription(
            MavrosState, Topics.MAVROS_STATE, self.on_mavros_state, STATE_QOS)
        self.create_subscription(
            Parkur3GuidanceStatus, '/parkur3/guidance_status',
            self.on_p3_status, STATE_QOS)

    def on_p3_status(self, msg):
        self.p3_status = msg

    def on_mavros_state(self, msg):
        self.fcu_mode = msg.mode or 'UNKNOWN'

    def _worker(self, filename, width=None, height=None):
        return Mp4Worker(
            os.path.join(self.session, filename), self.fps,
            width or self.width, height or self.height, self.max_queue,
            self.min_free, self.get_logger(), self.codec,
            'map' if filename.startswith('obstacle_map') else 'camera')

    def _reap_finalized(self):
        self.finalizing_workers = [
            worker for worker in self.finalizing_workers
            if worker.thread.is_alive()]

    def _finalize_active(self, reason='shutdown'):
        """Revoke active writers immediately and retain them until joined."""
        for attribute in ('camera_worker', 'map_worker'):
            worker = getattr(self, attribute)
            setattr(self, attribute, None)
            if worker is not None and worker.request_close(reason):
                self.finalizing_workers.append(worker)

    def _wait_for_finalizers(self):
        deadline = time.monotonic() + max(0.0, self.finalize_timeout)
        for worker in self.finalizing_workers:
            worker.wait_closed(max(0.0, deadline - time.monotonic()))
        self.finalizing_workers.clear()

    def on_state(self, msg):
        self._reap_finalized()
        self.state = msg.state
        self.parkur = int(msg.parkur)
        self.state_name = self._state_name(msg.state)
        if msg.flight_mode:
            self.fcu_mode = msg.flight_mode
        action = self.session_gate.update(msg.state)
        if action == 'START':
            self.session = unique_session_dir(self.records_root)
            self.camera_worker = self._worker('autonomy_camera.mp4')
            self.map_worker = self._worker(
                'obstacle_map.mp4', self.map_pixels, self.map_pixels)
            self.last_camera_stamp_ns = None
            self.last_map_stamp_ns = None
        elif action == 'FINALIZE':
            self._finalize_active(self.state_name)
        self.status_pub.publish(Bool(data=bool(
            self.camera_worker or self.map_worker)))

    @staticmethod
    def _state_name(state):
        for name in dir(MissionState):
            if name.startswith('STATE_') and getattr(MissionState, name) == state:
                return name[6:]
        return f'UNKNOWN_{state}'

    def on_hsv_image(self, msg):
        self.last_annotated_receipt = time.monotonic()
        self._on_image(msg, annotated=True)

    def on_raw_image(self, msg):
        # P1/P2 use raw because HSV output is not guaranteed there.  In P3,
        # raw is only a continuity fallback when annotated frames go stale.
        if self.parkur == 3 and self.last_annotated_receipt is not None:
            if time.monotonic() - self.last_annotated_receipt <= 1.5:
                return
        self._on_image(msg, annotated=False)

    def _on_image(self, msg, annotated):
        if self.camera_worker is None:
            return
        if annotated and self.parkur not in (0, 3):
            return
        current_stamp_ns = stamp_ns(msg.header.stamp)
        rate_stamp_ns = current_stamp_ns or self.get_clock().now().nanoseconds
        if not sample_due(
                self.last_camera_stamp_ns, rate_stamp_ns, self.fps):
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'Camera video cv_bridge error: {exc}')
            return
        frame = frame.copy()
        lines = [
            source_stamp_text(msg.header.stamp),
            f'PARKUR {self.parkur}  {self.state_name}  FCU {self.fcu_mode}',
        ]
        if self.parkur == 3 and self.p3_status is not None:
            status = self.p3_status
            lines.extend([
                f'GUIDANCE={status.controller_state} '
                f'TARGET_COLOR={status.target_color_name}',
                f'ACQUIRED={status.target_locked} DETECTED='
                f'{status.target_detected} CLASS={status.selected_class}',
                f'pixel_error_x_norm='
                f'{status.pixel_error_x / max(1.0, frame.shape[1]):.3f} '
                f'depth_valid={status.depth_valid} '
                f'depth={status.target_distance_m:.2f}m '
                f'area={status.bbox_area_ratio:.3f} '
                f'search={status.search_stage}',
            ])
        overlay_frame(frame, lines)
        if self.camera_worker.submit(frame):
            self.last_camera_stamp_ns = rate_stamp_ns
        if self.state != MissionState.STATE_PARKUR2:
            self._submit_inactive_map(msg.header.stamp, rate_stamp_ns)

    def _submit_inactive_map(self, stamp, rate_stamp_ns):
        if self.map_worker is None:
            return
        if not sample_due(self.last_map_stamp_ns, rate_stamp_ns, self.fps):
            return
        frame = render_inactive_map(
            self.map_pixels, self.state_name, self.parkur,
            source_stamp_text(stamp))
        if self.map_worker.submit(frame):
            self.last_map_stamp_ns = rate_stamp_ns

    def on_grid(self, msg):
        if (self.map_worker is None or
                self.state != MissionState.STATE_PARKUR2):
            return
        current_stamp_ns = stamp_ns(msg.header.stamp)
        rate_stamp_ns = current_stamp_ns or self.get_clock().now().nanoseconds
        if not sample_due(self.last_map_stamp_ns, rate_stamp_ns, self.fps):
            return
        frame = render_grid(
            msg, self.map_pixels, self.state_name,
            source_stamp_text(msg.header.stamp))
        if frame is not None and self.map_worker.submit(frame):
            self.last_map_stamp_ns = rate_stamp_ns

    def destroy_node(self):
        self._finalize_active('destroy_node')
        self._wait_for_finalizers()
        super().destroy_node()


def main(args=None):
    run_ros_node(VideoRecorderNode, args=args)


if __name__ == '__main__':
    main()
