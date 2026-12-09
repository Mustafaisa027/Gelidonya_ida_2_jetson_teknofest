import importlib.util
import queue
import subprocess
import threading
from pathlib import Path

import numpy as np

from builtin_interfaces.msg import Time
from mission_control.video_recorder_node import (
    Mp4Worker, RaceSession, SESSION_FINALIZED, SESSION_IDLE,
    SESSION_RECORDING, VideoRecorderNode, overlay_frame,
    render_inactive_map, sample_due, source_stamp_text, unique_session_dir)
from mission_interfaces.msg import MissionState


class Logger:
    def __init__(self):
        self.errors = []
        self.infos = []

    def error(self, message):
        self.errors.append(message)

    def info(self, message):
        self.infos.append(message)


def test_exact_one_hz_source_stamp_sampling_and_immediate_first_frame():
    assert sample_due(None, 1_000_000_000, 1.0)
    assert not sample_due(1_000_000_000, 1_500_000_000, 1.0)
    assert not sample_due(1_000_000_000, 1_999_000_000, 1.0)
    assert sample_due(1_000_000_000, 2_000_000_000, 1.0)


def test_ros_source_timestamp_text_is_explicit():
    text = source_stamp_text(Time(sec=1_700_000_000, nanosec=123_000_000))
    assert 'ROS 1700000000.123000000' in text
    assert 'ISO ' in text and 'UNAVAILABLE' not in text


def test_boot_ready_do_not_start_and_first_parkur1_starts_once():
    gate = RaceSession()
    assert gate.phase == SESSION_IDLE
    assert gate.update(MissionState.STATE_BOOT) is None
    assert gate.update(MissionState.STATE_READY) is None
    assert gate.update(MissionState.STATE_PARKUR1) == 'START'
    assert gate.phase == SESSION_RECORDING
    assert gate.update(MissionState.STATE_PARKUR1) is None


def test_p1_p2_p3_are_one_session_and_done_hold_finalizes_once():
    gate = RaceSession()
    assert gate.update(MissionState.STATE_PARKUR1) == 'START'
    assert gate.update(MissionState.STATE_PARKUR2) is None
    assert gate.update(MissionState.STATE_PARKUR3) is None
    assert gate.update(MissionState.STATE_DONE_HOLD) == 'FINALIZE'
    assert gate.phase == SESSION_FINALIZED
    assert gate.update(MissionState.STATE_DONE_HOLD) is None
    assert gate.update(MissionState.STATE_PARKUR1) is None


def test_terminal_direct_p1_and_p2_to_p1_glitch_do_not_restart():
    gate = RaceSession()
    gate.update(MissionState.STATE_PARKUR1)
    assert gate.update(MissionState.STATE_PARKUR2) is None
    assert gate.update(MissionState.STATE_PARKUR1) is None
    gate.update(MissionState.STATE_DONE_HOLD)
    assert gate.update(MissionState.STATE_PARKUR1) is None


def test_abort_ready_parkur1_starts_second_attempt():
    gate = RaceSession()
    assert gate.update(MissionState.STATE_PARKUR1) == 'START'
    assert gate.update(MissionState.STATE_PARKUR3_ABORT) == 'FINALIZE'
    assert gate.update(MissionState.STATE_READY) is None
    assert gate.update(MissionState.STATE_PARKUR1) == 'START'
    assert gate.phase == SESSION_RECORDING


def test_reset_sequence_is_invalidated_by_non_prestart_state():
    gate = RaceSession()
    gate.update(MissionState.STATE_PARKUR1)
    gate.update(MissionState.STATE_DONE_HOLD)
    gate.update(MissionState.STATE_READY)
    gate.update(MissionState.STATE_PARKUR2)
    assert gate.update(MissionState.STATE_PARKUR1) is None


def test_abort_finalizes():
    gate = RaceSession()
    gate.update(MissionState.STATE_PARKUR1)
    assert gate.update(MissionState.STATE_PARKUR3_ABORT) == 'FINALIZE'


def test_overlay_burns_timestamp_state_parkur_and_mode(monkeypatch):
    drawn = []
    monkeypatch.setattr('mission_control.video_recorder_node.cv2.putText',
                        lambda _frame, text, *args: drawn.append(text))
    frame = np.zeros((100, 300, 3), dtype=np.uint8)
    overlay_frame(frame, ['2026-08-20T16:04:32.417+03:00  ROS 1.2',
                          'PARKUR 1  PARKUR1  FCU AUTO'])
    assert any('ROS' in text and '2026-' in text for text in drawn)
    assert any('PARKUR 1' in text and 'PARKUR1' in text and 'AUTO' in text
               for text in drawn)


def test_inactive_map_frame_is_explicit():
    frame = render_inactive_map(120, 'PARKUR1', 1, 'ISO test ROS 1.0')
    assert frame.shape == (120, 120, 3)
    assert np.any(frame != 25)


def test_queue_overflow_drops_oldest_without_blocking():
    worker = object.__new__(Mp4Worker)
    worker.accepting = True
    worker.failed = False
    worker.frames_dropped = 0
    worker.queue = queue.Queue(maxsize=1)
    worker._close_lock = threading.Lock()
    assert worker.submit(np.zeros((2, 2, 3), dtype=np.uint8))
    newest = np.ones((2, 2, 3), dtype=np.uint8)
    assert worker.submit(newest)
    assert worker.frames_dropped == 1
    assert np.array_equal(worker.queue.get_nowait(), newest)


def test_mp4_worker_finalizes_and_writer_failure_is_isolated(tmp_path):
    logger = Logger()
    path = tmp_path / 'autonomy_camera.mp4'
    worker = Mp4Worker(str(path), 1.0, 64, 48, 4, 0.0, logger)
    for value in range(4):
        worker.submit(np.full((48, 64, 3), value * 40, dtype=np.uint8))
    # Simulate terminal callback immediately followed by process shutdown:
    # callback revokes authority, shutdown performs the bounded join.
    assert worker.request_close()
    assert not worker.active
    assert worker.wait_closed(10.0)
    assert path.is_file() and path.stat().st_size > 0
    probe = subprocess.run(
        ['ffprobe', '-v', 'error', '-show_entries', 'format=format_name',
         '-of', 'default=noprint_wrappers=1:nokey=1', str(path)],
        check=True, capture_output=True, text=True)
    assert 'mp4' in probe.stdout
    assert not (tmp_path / 'autonomy_camera.inprogress.mp4').exists()
    assert worker.committed and worker.returncode == 0
    assert any('FFPROBE_VALID' in line for line in logger.infos)

    broken = Mp4Worker(str(tmp_path / 'bad.mp4'), 2.0, 64, 48, 2, 0.0,
                       logger, codec='definitely_not_a_codec')
    broken.submit(np.zeros((48, 64, 3), dtype=np.uint8))
    broken.close()  # must not propagate worker/ffmpeg failure
    assert broken.failed or logger.errors


class FakeThread:
    def __init__(self):
        self.alive = True

    def is_alive(self):
        return self.alive


class FakeWorker:
    def __init__(self):
        self.thread = FakeThread()
        self.close_requests = 0
        self.waits = 0

    def request_close(self, _reason='close'):
        self.close_requests += 1
        return self.close_requests == 1

    def wait_closed(self, _timeout):
        self.waits += 1
        self.thread.alive = False
        return True


def test_terminal_tracks_workers_and_shutdown_waits_without_duplicate_close():
    subject = type('RecorderHarness', (), {})()
    subject.camera_worker = FakeWorker()
    subject.map_worker = FakeWorker()
    camera = subject.camera_worker
    obstacle_map = subject.map_worker
    subject.finalizing_workers = []
    subject.finalize_timeout = 1.0
    VideoRecorderNode._finalize_active(subject)
    assert subject.camera_worker is None and subject.map_worker is None
    assert subject.finalizing_workers == [camera, obstacle_map]
    VideoRecorderNode._finalize_active(subject)
    assert camera.close_requests == 1 and obstacle_map.close_requests == 1
    VideoRecorderNode._wait_for_finalizers(subject)
    assert camera.waits == 1 and obstacle_map.waits == 1
    assert subject.finalizing_workers == []


def test_exact_deliverable_names_unique_run_and_no_ground_image_publisher():
    source = Path(__file__).parents[1].joinpath(
        'mission_control/video_recorder_node.py').read_text()
    assert "'autonomy_camera.mp4'" in source
    assert "'obstacle_map.mp4'" in source
    assert 'create_publisher(\n            Image' not in source
    forbidden_transport = (
        'RTSP', 'WebSocket', 'http://', 'https://', 'scp ', 'cloud upload')
    assert all(term not in source for term in forbidden_transport)
    assert 'telemetry.csv' not in source
    assert 'csv.writer' not in source


def test_production_launch_has_video_but_no_jetson_telemetry_logger():
    launch = Path(__file__).parents[1].joinpath(
        'launch/mission_bringup.launch.py').read_text()
    assert "executable='video_recorder_node'" in launch
    assert "executable='telemetry_logger_node'" not in launch


def load_converter():
    path = Path(__file__).parents[3] / 'tools/export_teknofest_telemetry.py'
    spec = importlib.util.spec_from_file_location('telemetry_export', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_offline_dataflash_mapping_and_rate_audit(tmp_path):
    converter = load_converter()
    records = {}
    for kind, fields in converter.MANDATORY.items():
        records[kind] = []
        for second in range(3):
            row = {name: 0.0 for name in fields}
            row['TimeUS'] = second * 1_000_000
            row.update({'Lat': 41.0, 'Lng': 29.0, 'Spd': 0.6,
                        'Roll': 1.0, 'Pitch': 2.0, 'Yaw': 90.0,
                        'Tar': 0.6, 'DesYaw': 95.0})
            records[kind].append({name: row[name] for name in fields})
    rows = list(converter.rows_from_records(records))
    assert len(rows) == 3
    assert rows[0] == (0.0, 41.0, 29.0, 0.6, 1.0, 2.0, 90.0, 0.6, 95.0)


def test_run_ids_are_unique(tmp_path):
    first = unique_session_dir(str(tmp_path), 'run')
    second = unique_session_dir(str(tmp_path), 'run')
    assert first != second


def test_fragmented_inprogress_command_and_minimum_fps(tmp_path):
    worker = object.__new__(Mp4Worker)
    worker.width = 64
    worker.height = 48
    worker.fps = 1.0
    worker.codec = 'libx264'
    worker.path = str(tmp_path / 'recording.inprogress.mp4')
    command = worker._command()
    flags = command[command.index('-movflags') + 1]
    assert 'empty_moov' in flags
    assert 'frag_keyframe' in flags
    assert 'default_base_moof' in flags
    assert float(command[command.index('-r') + 1]) >= 1.0


def test_repeated_finalize_closes_stdin_once(tmp_path):
    logger = Logger()
    worker = Mp4Worker(
        str(tmp_path / 'once.mp4'), 1.0, 64, 48, 2, 0.0, logger)
    worker.submit(np.zeros((48, 64, 3), dtype=np.uint8))
    assert worker.request_close('DONE_HOLD')
    assert not worker.request_close('destroy_node')
    assert worker.wait_closed(10.0)
    assert sum(line == 'FFMPEG_STDIN_CLOSED' for line in logger.infos) == 1
    assert sum('FINALIZE_REQUESTED' in line for line in logger.infos) == 1
