import math
import struct

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)

from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, Float32MultiArray
from mission_interfaces.msg import MissionState, ObstacleFilterStatus


def cloud_subscription_required(mission_state, dry_run_force_active=False):
    """Pure perception gate; it grants no mission or motion authority."""
    return (bool(dry_run_force_active) or
            mission_state == MissionState.STATE_PARKUR2)


def source_structure_valid(msg):
    """Reject malformed/zero-sized sources; finite-point health is separate."""
    fields = {field.name: field for field in msg.fields}
    offsets = {name: int(field.offset) for name, field in fields.items()}
    if not all(name in offsets for name in ('x', 'y', 'z')):
        return False
    if not all(
            int(fields[name].datatype) == PointField.FLOAT32 and
            int(fields[name].count) == 1 for name in ('x', 'y', 'z')):
        return False
    if int(msg.width) <= 0 or int(msg.height) <= 0:
        return False
    required_step = max(offsets[name] for name in ('x', 'y', 'z')) + 4
    if int(msg.point_step) < required_step:
        return False
    if int(msg.row_step) < int(msg.width) * int(msg.point_step):
        return False
    return len(msg.data) >= int(msg.row_step) * int(msg.height)


def xyz_array(msg, stride=1):
    """Return a row-padding/endianness-aware sampled XYZ NumPy view."""
    if not source_structure_valid(msg):
        return np.empty((0, 3), dtype=np.float32)
    offsets = {field.name: int(field.offset) for field in msg.fields}
    endian = '>' if bool(msg.is_bigendian) else '<'
    dtype = np.dtype({
        'names': ('x', 'y', 'z'),
        'formats': (endian + 'f4', endian + 'f4', endian + 'f4'),
        'offsets': (offsets['x'], offsets['y'], offsets['z']),
        'itemsize': int(msg.point_step),
    })
    cloud = np.ndarray(
        shape=(int(msg.height), int(msg.width)), dtype=dtype,
        buffer=memoryview(msg.data),
        strides=(int(msg.row_step), int(msg.point_step)))
    sampled = cloud.reshape(-1)[::max(1, int(stride))]
    # astype handles big-endian inputs and gives one compact array for masks.
    return np.column_stack((sampled['x'], sampled['y'], sampled['z'])).astype(
        np.float32, copy=False)


def filter_xyz(points, coordinate_mode, min_forward, max_forward,
               max_lateral, min_height, max_height, voxel_size,
               max_output_points):
    """Vectorized equivalent of the legacy finite/ROI/first-voxel loop."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    finite_mask = np.isfinite(points).all(axis=1)
    finite_points = points[finite_mask]
    # Legacy struct.unpack_from produced Python float (double) comparisons.
    # Promote only the compact sampled coordinates to retain exact boundaries.
    finite = finite_points.astype(np.float64)
    if coordinate_mode == 'optical':
        axes = np.column_stack((finite[:, 2], -finite[:, 0], -finite[:, 1]))
    else:
        axes = finite
    roi_mask = (
        (axes[:, 0] >= float(min_forward)) &
        (axes[:, 0] <= float(max_forward)) &
        (np.abs(axes[:, 1]) <= float(max_lateral)) &
        (axes[:, 2] >= float(min_height)) &
        (axes[:, 2] <= float(max_height)))
    roi_positions = np.flatnonzero(roi_mask)
    roi_points = finite_points[roi_mask]
    roi_axes = axes[roi_mask]

    if float(voxel_size) > 0.0 and len(roi_points):
        keys = np.trunc(roi_axes / float(voxel_size)).astype(np.int64)
        _unique, first = np.unique(keys, axis=0, return_index=True)
        selected = np.sort(first)
    else:
        selected = np.arange(len(roi_points), dtype=np.int64)

    limit = max(0, int(max_output_points))
    if limit and len(selected) >= limit:
        selected = selected[:limit]
        # The old loop stopped as soon as the Nth unique voxel was accepted.
        cutoff_finite = int(roi_positions[int(selected[-1])])
        input_count = cutoff_finite + 1
        roi_count = int(np.count_nonzero(roi_mask[:cutoff_finite + 1]))
        finite = finite[:cutoff_finite + 1]
        axes = axes[:cutoff_finite + 1]
    else:
        input_count = len(finite)
        roi_count = len(roi_points)

    output = roi_points[selected] if len(selected) else np.empty(
        (0, 3), dtype=np.float32)
    return finite, axes, output, int(input_count), int(roi_count)


class PointCloudFilterNode(Node):
    """
    ZED2i ham PointCloud2 verisini filtreler.

    Yalnız engel olabilecek
    noktaları /perception/filtered_obstacle_cloud topic'i olarak yayınlar.

    Girdi:
        /zed/zed_node/point_cloud/cloud_registered

    Çıktı:
        /perception/filtered_obstacle_cloud
        /perception/filter_stats
    """

    def __init__(self):
        super().__init__('pointcloud_filter_node')

        self.declare_parameter(
            'cloud_topic',
            '/zed/zed_node/point_cloud/cloud_registered'
        )

        self.declare_parameter(
            'output_topic',
            '/perception/filtered_obstacle_cloud'
        )

        # coordinate_mode:
        # ros:
        #   forward = x
        #   lateral = y
        #   height  = z
        #
        # optical:
        #   forward = z
        #   lateral = -x
        #   height  = -y
        self.declare_parameter('coordinate_mode', 'ros')

        # Parkur-2 için değerlendirme mesafesi
        self.declare_parameter('min_forward', 0.30)
        self.declare_parameter('max_forward', 3.00)

        # Sağ-sol filtreleme genişliği
        self.declare_parameter('max_lateral', 4.00)

        # Su yüzeyi / zemin / gökyüzü filtresi.
        # DİKKAT: height ekseni zed_left_camera_frame'in z'sidir, yani SU
        # HATTINA DEĞİL KAMERA MERCEĞİNE göredir. Kamera su hattının üstünde
        # olduğu için suda yüzen duba HER ZAMAN negatif z'dedir; pozitif bir
        # min_height dubayı tümüyle eler (saha logu 20.08: ROI:0 OUT:0).
        # Kural:  min_height = -(kamera_su_ustu_yuksekligi - 0.15)
        # 0.50 m montaj -> -0.35. Kamera aşağı eğikse uzak su yüzeyi bandın
        # içine girer; o durumda -0.20'ye çek (bkz. mission_params.yaml).
        self.declare_parameter('min_height', -0.35)
        self.declare_parameter('max_height', 0.40)

        # Yoğun point cloud Jetson'u yormasın diye örnekleme
        self.declare_parameter('point_stride', 2)

        # Voxel downsample: aynı küçük hücre içindeki noktaları azaltır.
        # 0.05 m = 5 cm voxel
        self.declare_parameter('voxel_size', 0.05)

        # Çok fazla nokta yayınlanırsa RViz ve Jetson yorulur.
        self.declare_parameter('max_output_points', 20000)

        self.declare_parameter('print_debug', True)
        self.declare_parameter('dry_run_force_active', False)

        self.cloud_topic = self.get_parameter('cloud_topic').value
        self.output_topic = self.get_parameter('output_topic').value

        self.coordinate_mode = self.get_parameter('coordinate_mode').value

        self.min_forward = float(self.get_parameter('min_forward').value)
        self.max_forward = float(self.get_parameter('max_forward').value)
        self.max_lateral = float(self.get_parameter('max_lateral').value)

        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)

        self.point_stride = int(self.get_parameter('point_stride').value)
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.max_output_points = int(self.get_parameter('max_output_points').value)

        self.print_debug = bool(self.get_parameter('print_debug').value)
        self.dry_run_force_active = bool(
            self.get_parameter('dry_run_force_active').value)
        self.debug_counter = 0
        self.parkur2_active = False

        # Mission state TRANSIENT_LOCAL oldugu icin gec baslayan node da son
        # durumu alir. Sayisal state kopyalamak yerine mesaj sabitini kullan.
        state_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_sub = self.create_subscription(
            MissionState, '/mission/state', self.mission_state_callback,
            state_qos)

        # Raw cloud aboneligi yalniz Parkur-2'de olusturulur. ZED wrapper
        # subscriber yokken point cloud retrieve/publish isini yapmaz.
        self.cloud_sub = None

        self.filtered_pub = self.create_publisher(
            PointCloud2,
            self.output_topic,
            10
        )

        self.stats_pub = self.create_publisher(
            Float32MultiArray,
            '/perception/filter_stats',
            10
        )
        self.health_pub = self.create_publisher(
            ObstacleFilterStatus, '/perception/filter_status', 10)

        self.get_logger().info(f'Listening: {self.cloud_topic}')
        self.get_logger().info(f'Publishing filtered cloud: {self.output_topic}')
        self.get_logger().info(f'Coordinate mode: {self.coordinate_mode}')

    def mission_state_callback(self, msg):
        active = cloud_subscription_required(
            msg.state, self.dry_run_force_active)
        if active == self.parkur2_active:
            return
        self.parkur2_active = active
        if active:
            self.cloud_sub = self.create_subscription(
                PointCloud2, self.cloud_topic, self.cloud_callback,
                qos_profile_sensor_data)
            self.get_logger().info(
                'Cloud filtering enabled' +
                (' (dry-run perception override)'
                 if self.dry_run_force_active else ' for Parkur-2'))
        elif self.cloud_sub is not None:
            self.destroy_subscription(self.cloud_sub)
            self.cloud_sub = None
            self.get_logger().info('Parkur-2 cloud filtering disabled')

    def read_points_xyz(self, cloud_msg):
        fields = {field.name: field.offset for field in cloud_msg.fields}

        if 'x' not in fields or 'y' not in fields or 'z' not in fields:
            self.get_logger().warn('PointCloud2 does not contain x/y/z fields.')
            return

        x_offset = fields['x']
        y_offset = fields['y']
        z_offset = fields['z']

        point_step = cloud_msg.point_step
        data = cloud_msg.data

        stride = max(1, self.point_stride)
        step = point_step * stride

        for i in range(0, len(data), step):
            try:
                x = struct.unpack_from('f', data, i + x_offset)[0]
                y = struct.unpack_from('f', data, i + y_offset)[0]
                z = struct.unpack_from('f', data, i + z_offset)[0]
            except struct.error:
                continue

            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                yield x, y, z

    def convert_point(self, x, y, z):
        """
        Filtreleme için noktayı ortak eksene çevirir.

        forward: ileri
        lateral: sol pozitif
        height : yukarı pozitif
        """
        if self.coordinate_mode == 'optical':
            forward = z
            lateral = -x
            height = -y
        else:
            forward = x
            lateral = y
            height = z

        return forward, lateral, height

    def pass_filter(self, forward, lateral, height):
        if forward < self.min_forward or forward > self.max_forward:
            return False

        if abs(lateral) > self.max_lateral:
            return False

        if height < self.min_height or height > self.max_height:
            return False

        return True

    def voxel_key(self, forward, lateral, height):
        v = self.voxel_size

        if v <= 0.0:
            return None

        return (
            int(forward / v),
            int(lateral / v),
            int(height / v)
        )

    def create_xyz_cloud(self, header, points):
        """
        Sadece x, y, z alanlarına sahip PointCloud2 üretir.

        Not:
        Burada yayınlanan x,y,z, orijinal ZED frame'indeki x,y,z değerleridir.
        Yani RViz'de ham point cloud ile aynı frame'de doğru görünür.
        """
        msg = PointCloud2()
        msg.header = header

        msg.height = 1
        points = np.asarray(points, dtype='<f4').reshape(-1, 3)
        msg.width = len(points)

        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * len(points)
        msg.is_dense = True

        msg.data = np.ascontiguousarray(points).tobytes()

        return msg

    def cloud_callback(self, msg):
        # Parkur-2 disinda PointCloud2 verisine dokunma: deserialize, voxel ve
        # yeni cloud allocation maliyetlerini tamamen atla.
        if not self.parkur2_active:
            return

        sampled = xyz_array(msg, self.point_stride)
        finite, axes, output_points, input_count, roi_count = filter_xyz(
            sampled, self.coordinate_mode, self.min_forward,
            self.max_forward, self.max_lateral, self.min_height,
            self.max_height, self.voxel_size, self.max_output_points)
        if len(axes):
            minima = axes.min(axis=0)
            maxima = axes.max(axis=0)
        else:
            minima = maxima = (0.0, 0.0, 0.0)

        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = msg.header.frame_id

        health = ObstacleFilterStatus()
        health.header = header
        health.source_frame_valid = bool(
            source_structure_valid(msg) and input_count > 0)
        health.input_point_count = input_count
        health.roi_point_count = roi_count
        health.output_point_count = len(output_points)
        # Publish health first so the matching filtered frame can be classified.
        self.health_pub.publish(health)

        filtered_cloud = self.create_xyz_cloud(header, output_points)
        self.filtered_pub.publish(filtered_cloud)

        stats = Float32MultiArray()
        stats.data = [
            float(input_count),
            float(roi_count),
            float(len(output_points)),
            float(minima[0]), float(maxima[0]),
            float(minima[1]), float(maxima[1]),
            float(minima[2]), float(maxima[2]),
        ]
        self.stats_pub.publish(stats)

        self.debug_counter += 1

        if self.print_debug and self.debug_counter % 10 == 0:
            self.get_logger().info(
                f'INPUT:{input_count} '
                f'ROI:{roi_count} '
                f'OUT:{len(output_points)} '
                f'FWD[{minima[0]:.2f},{maxima[0]:.2f}] '
                f'LAT[{minima[1]:.2f},{maxima[1]:.2f}] '
                f'H[{minima[2]:.2f},{maxima[2]:.2f}]'
            )


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudFilterNode()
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
