import importlib.util
from pathlib import Path


ROOT = Path(__file__).parents[3]


def load(name):
    path = ROOT / 'tools' / name
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_video_converter_orders_segments(tmp_path):
    tool = load('video_segments_to_mp4.py')
    for name in ('parkur3_hsv_0010.ts', 'parkur3_hsv_0002.ts',
                 'parkur3_hsv_0001.ts'):
        (tmp_path / name).touch()
    assert [p.name for p in tool.ordered_segments(tmp_path)] == [
        'parkur3_hsv_0001.ts', 'parkur3_hsv_0002.ts',
        'parkur3_hsv_0010.ts']


def test_bin_converter_is_local_only():
    source = (ROOT / 'tools/cuav_bin_to_csv.py').read_text()
    forbidden = ('rclpy', '/dev/', 'serial.Serial', 'mavros', 'log_transfer')
    assert all(token not in source for token in forbidden)
    assert "mavlink_connection" in source


def test_video_converter_has_no_ros_or_vehicle_access():
    source = (ROOT / 'tools/video_segments_to_mp4.py').read_text()
    assert 'rclpy' not in source
    assert 'mavros' not in source
    assert '/dev/' not in source
