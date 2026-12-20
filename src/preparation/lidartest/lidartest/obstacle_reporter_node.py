#!/usr/bin/env python3
"""
obstacle_reporter_node.py

Monitors physical front/rear YDLIDAR connection status, logs connection state
("Lidar depan connect", "Lidar belakang connect"), transforms active scan
points into base_link, clusters obstacles, and publishes human-readable
obstacle coordinates to /lidartest/obstacles (for `ros2 topic echo`) as well
as structured PoseArray to /lidartest/obstacle_poses.
"""

import math
from typing import Dict, List, Optional, Tuple

from geometry_msgs.msg import Pose, PoseArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros


MODE_TO_TOPIC = {
    'front': '/front_scan',
    'rear': '/rear_scan',
    'merge': '/scan',
}

VALID_MODES = tuple(MODE_TO_TOPIC.keys())


def _quat_to_rot_matrix(x: float, y: float, z: float, w: float) -> Tuple[Tuple[float, ...], ...]:
    """Convert quaternion (x, y, z, w) to a 3x3 rotation matrix."""
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


class ObstacleReporterNode(Node):
    """Computes and publishes obstacle coordinates in base_link for LiDAR tuning."""

    def __init__(self) -> None:
        super().__init__('obstacle_reporter_node')

        self.declare_parameter('display_mode', 'merge')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('scan_timeout', 2.0)
        self.declare_parameter('cluster_tolerance', 0.18)
        self.declare_parameter('max_clusters', 6)

        self._mode = self._normalize_mode(self.get_parameter('display_mode').value)
        self._target_frame = str(self.get_parameter('target_frame').value)
        self._publish_rate = max(0.2, float(self.get_parameter('publish_rate').value))
        self._scan_timeout = max(0.5, float(self.get_parameter('scan_timeout').value))
        self._cluster_tol = max(0.05, float(self.get_parameter('cluster_tolerance').value))
        self._max_clusters = max(1, int(self.get_parameter('max_clusters').value))

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._scans: Dict[str, Tuple[LaserScan, float]] = {}
        self._connected: Dict[str, Optional[bool]] = {'front': None, 'rear': None}

        # Subscribe to all scan topics with sensor-data QoS (compatible with BestEffort and Reliable)
        for key, topic in MODE_TO_TOPIC.items():
            self.create_subscription(
                LaserScan,
                topic,
                lambda msg, k=key: self._on_scan(k, msg),
                qos_profile_sensor_data,
            )

        mode_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(String, '/lidartest/mode', self._on_mode_msg, mode_qos)

        self._obstacles_pub = self.create_publisher(String, '/lidartest/obstacles', 10)
        self._poses_pub = self.create_publisher(PoseArray, '/lidartest/obstacle_poses', 10)
        self._status_pub = self.create_publisher(String, '/lidartest/status', 10)

        self.create_timer(1.0 / self._publish_rate, self._on_timer)
        self.get_logger().info(
            f'obstacle_reporter_node aktif (mode={self._mode}, frame={self._target_frame}). '
            'Jalankan: ros2 topic echo /lidartest/obstacles'
        )

    @staticmethod
    def _normalize_mode(raw: str) -> str:
        val = str(raw).strip().lower()
        aliases = {
            '1': 'front',
            'depan': 'front',
            'front': 'front',
            '2': 'rear',
            'belakang': 'rear',
            'rear': 'rear',
            '3': 'merge',
            'merged': 'merge',
            'both': 'merge',
            'merge': 'merge',
        }
        return aliases.get(val, 'merge')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, key: str, msg: LaserScan) -> None:
        self._scans[key] = (msg, self._now_sec())

    def _on_mode_msg(self, msg: String) -> None:
        new_mode = self._normalize_mode(msg.data)
        if new_mode != self._mode:
            self._mode = new_mode
            self.get_logger().info(f'Mode obstacle reporter diubah ke: {self._mode.upper()}')

    def _update_connection_logs(self, now: float) -> Tuple[bool, bool]:
        labels = {
            'front': 'Lidar depan',
            'rear': 'Lidar belakang',
        }
        states = {}
        for key, label in labels.items():
            entry = self._scans.get(key)
            alive = entry is not None and (now - entry[1]) <= self._scan_timeout
            states[key] = alive
            prev = self._connected[key]
            if prev is None and alive:
                self.get_logger().info(f'{label} connect')
                self._connected[key] = True
            elif prev is False and alive:
                self.get_logger().info(f'{label} connect')
                self._connected[key] = True
            elif prev is True and not alive:
                self.get_logger().warn(f'{label} disconnect (tidak ada data scan)')
                self._connected[key] = False
            elif prev is None and not alive:
                # Keep None until timeout or first connect, wait up to 5s before marking False
                pass

        return states['front'], states['rear']

    def _scan_to_target_points(self, scan: LaserScan) -> List[Tuple[float, float, float, float]]:
        """Transform LaserScan points to target_frame -> list of (x, y, dist, angle_deg)."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._target_frame,
                scan.header.frame_id,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1),
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f'Menunggu TF {self._target_frame} <- {scan.header.frame_id}: {exc}',
                throttle_duration_sec=3.0,
            )
            return []

        t = tf.transform.translation
        q = tf.transform.rotation
        rot = _quat_to_rot_matrix(q.x, q.y, q.z, q.w)

        points: List[Tuple[float, float, float, float]] = []
        angle = scan.angle_min
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                lx = r * math.cos(angle)
                ly = r * math.sin(angle)
                wx = rot[0][0] * lx + rot[0][1] * ly + t.x
                wy = rot[1][0] * lx + rot[1][1] * ly + t.y
                dist = math.hypot(wx, wy)
                ang_deg = math.degrees(math.atan2(wy, wx))
                points.append((wx, wy, dist, ang_deg))
            angle += scan.angle_increment
        return points

    def _cluster_points(
        self, points: List[Tuple[float, float, float, float]]
    ) -> List[Dict[str, float]]:
        """Group spatially adjacent scan hits into obstacle clusters."""
        if not points:
            return []

        clusters_raw: List[List[Tuple[float, float, float, float]]] = [[points[0]]]
        for pt in points[1:]:
            prev = clusters_raw[-1][-1]
            if math.hypot(pt[0] - prev[0], pt[1] - prev[1]) <= self._cluster_tol:
                clusters_raw[-1].append(pt)
            else:
                clusters_raw.append([pt])

        # Merge wrap-around boundary if first and last points belong to the same obstacle
        if len(clusters_raw) > 1:
            first_pt = clusters_raw[0][0]
            last_pt = clusters_raw[-1][-1]
            if math.hypot(first_pt[0] - last_pt[0], first_pt[1] - last_pt[1]) <= self._cluster_tol:
                clusters_raw[0] = clusters_raw[-1] + clusters_raw[0]
                clusters_raw.pop()

        summaries: List[Dict[str, float]] = []
        for grp in clusters_raw:
            closest = min(grp, key=lambda p: p[2])
            cx = sum(p[0] for p in grp) / len(grp)
            cy = sum(p[1] for p in grp) / len(grp)
            summaries.append({
                'closest_x': closest[0],
                'closest_y': closest[1],
                'closest_dist': closest[2],
                'closest_deg': closest[3],
                'center_x': cx,
                'center_y': cy,
                'center_dist': math.hypot(cx, cy),
                'center_deg': math.degrees(math.atan2(cy, cx)),
                'count': float(len(grp)),
            })

        summaries.sort(key=lambda c: c['closest_dist'])
        return summaries

    @staticmethod
    def _sector_nearest(
        points: List[Tuple[float, float, float, float]],
        min_deg: float,
        max_deg: float,
        wrap_back: bool = False,
    ) -> Optional[Tuple[float, float, float, float]]:
        if wrap_back:
            in_sector = [p for p in points if abs(p[3]) >= min_deg]
        else:
            in_sector = [p for p in points if min_deg <= p[3] <= max_deg]
        return min(in_sector, key=lambda p: p[2]) if in_sector else None

    def _on_timer(self) -> None:
        now = self._now_sec()
        front_ok, rear_ok = self._update_connection_logs(now)

        status_msg = String()
        status_msg.data = (
            f'front={"connect" if front_ok else "disconnect"};'
            f'rear={"connect" if rear_ok else "disconnect"};'
            f'mode={self._mode}'
        )
        self._status_pub.publish(status_msg)

        entry = self._scans.get(self._mode)
        scan_alive = entry is not None and (now - entry[1]) <= self._scan_timeout

        front_str = 'Lidar depan connect' if front_ok else 'Lidar depan BELUM connect'
        rear_str = 'Lidar belakang connect' if rear_ok else 'Lidar belakang BELUM connect'

        lines = [
            f'=== LIDARTEST OBSTACLE REPORT [MODE: {self._mode.upper()}] ===',
            f'Status  : {front_str} | {rear_str}',
            f'Frame   : {self._target_frame} (+X=Depan, +Y=Kiri, -Y=Kanan, -X=Belakang)',
        ]

        pose_array = PoseArray()
        pose_array.header.stamp = self.get_clock().now().to_msg()
        pose_array.header.frame_id = self._target_frame

        if not scan_alive:
            lines.append(f'Data    : Menunggu scan pada topic {MODE_TO_TOPIC[self._mode]} ...')
            self._obstacles_pub.publish(String(data='\n'.join(lines)))
            self._poses_pub.publish(pose_array)
            return

        points = self._scan_to_target_points(entry[0])
        if not points:
            lines.append('Data    : Tidak ada titik obstacle valid dalam jangkauan.')
            self._obstacles_pub.publish(String(data='\n'.join(lines)))
            self._poses_pub.publish(pose_array)
            return

        nearest = min(points, key=lambda p: p[2])
        lines.append(
            f'Terdekat: x={nearest[0]:+.2f} m, y={nearest[1]:+.2f} m | '
            f'jarak={nearest[2]:.2f} m | sudut={nearest[3]:+.1f} deg'
        )

        sec_front = self._sector_nearest(points, -30.0, 30.0)
        sec_left = self._sector_nearest(points, 60.0, 120.0)
        sec_right = self._sector_nearest(points, -120.0, -60.0)
        sec_rear = self._sector_nearest(points, 150.0, 180.0, wrap_back=True)

        def fmt_sec(val: Optional[Tuple[float, float, float, float]]) -> str:
            return f'{val[2]:.2f}m ({val[0]:+.2f},{val[1]:+.2f})' if val else '-'

        lines.append(
            f'Sektor  : Depan={fmt_sec(sec_front)} | Kiri={fmt_sec(sec_left)} | '
            f'Kanan={fmt_sec(sec_right)} | Belakang={fmt_sec(sec_rear)}'
        )

        clusters = self._cluster_points(points)
        lines.append(f'Cluster : {len(clusters)} obstacle terdeteksi (top {min(len(clusters), self._max_clusters)}):')
        for idx, cl in enumerate(clusters[: self._max_clusters], start=1):
            lines.append(
                f'  [{idx}] terdekat=({cl["closest_x"]:+.2f}, {cl["closest_y"]:+.2f}) m | '
                f'pusat=({cl["center_x"]:+.2f}, {cl["center_y"]:+.2f}) m | '
                f'jarak={cl["closest_dist"]:.2f} m | sudut={cl["closest_deg"]:+.1f} deg '
                f'(pts={int(cl["count"])})'
            )
            pose = Pose()
            pose.position.x = cl['closest_x']
            pose.position.y = cl['closest_y']
            pose.position.z = 0.0
            pose.orientation.w = 1.0
            pose_array.poses.append(pose)

        self._obstacles_pub.publish(String(data='\n'.join(lines)))
        self._poses_pub.publish(pose_array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleReporterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
