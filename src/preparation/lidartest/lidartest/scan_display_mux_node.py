#!/usr/bin/env python3
"""
scan_display_mux_node.py

Multiplexes /front_scan, /rear_scan, or merged /scan onto a single RViz topic
(/lidartest/display_scan) according to /lidartest/mode ("front" | "rear" | "merge"),
so the operator never needs to toggle checkboxes inside RViz2.
"""

import math
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros
from visualization_msgs.msg import Marker


MODE_TO_TOPIC = {
    'front': '/front_scan',
    'rear': '/rear_scan',
    'merge': '/scan',
}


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


class ScanDisplayMuxNode(Node):
    """Routes only the operator-selected scan stream to /lidartest/display_scan for RViz2."""

    def __init__(self) -> None:
        super().__init__('scan_display_mux_node')

        self.declare_parameter('display_mode', 'merge')
        self.declare_parameter('scan_timeout', 1.5)
        self.declare_parameter('target_frame', 'base_link')

        self._mode = _normalize_mode(self.get_parameter('display_mode').value)
        self._scan_timeout = max(0.3, float(self.get_parameter('scan_timeout').value))
        self._target_frame = str(self.get_parameter('target_frame').value)

        self._last_scan_times: Dict[str, float] = {}
        self._cleared_stale = False

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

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
        self.create_subscription(String, '/lidartest/mode', self._on_mode, mode_qos)

        display_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._display_pub = self.create_publisher(LaserScan, '/lidartest/display_scan', display_qos)
        self._marker_pub = self.create_publisher(Marker, '/lidartest/nearest_marker', 10)

        self.create_timer(0.5, self._check_stale)
        self.get_logger().info(
            f'scan_display_mux_node siap (mode={self._mode}) -> /lidartest/display_scan'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_mode(self, msg: String) -> None:
        next_mode = _normalize_mode(msg.data)
        if next_mode != self._mode:
            self._mode = next_mode
            self._cleared_stale = False
            self.get_logger().info(f'Tampilan RViz diubah ke mode: [{self._mode.upper()}]')
            # Clear old points immediately if the newly selected scan is not currently streaming
            last_t = self._last_scan_times.get(self._mode)
            if last_t is None or (self._now_sec() - last_t) > self._scan_timeout:
                self._publish_empty()

    def _on_scan(self, key: str, msg: LaserScan) -> None:
        self._last_scan_times[key] = self._now_sec()
        if key != self._mode:
            return
        self._cleared_stale = False
        self._display_pub.publish(msg)
        self._publish_nearest_marker(msg)

    def _check_stale(self) -> None:
        last_t = self._last_scan_times.get(self._mode)
        if last_t is None or (self._now_sec() - last_t) > self._scan_timeout:
            if not self._cleared_stale:
                self._publish_empty()
                self._cleared_stale = True

    def _publish_empty(self) -> None:
        empty = LaserScan()
        empty.header.stamp = self.get_clock().now().to_msg()
        empty.header.frame_id = self._target_frame
        empty.angle_min = -math.pi
        empty.angle_max = math.pi
        empty.angle_increment = 0.01
        empty.range_min = 0.03
        empty.range_max = 12.0
        self._display_pub.publish(empty)

        delete_marker = Marker()
        delete_marker.header = empty.header
        delete_marker.ns = 'lidartest_nearest'
        delete_marker.id = 1
        delete_marker.action = Marker.DELETE
        self._marker_pub.publish(delete_marker)

    def _publish_nearest_marker(self, scan: LaserScan) -> None:
        best_r = float('inf')
        best_angle = 0.0
        angle = scan.angle_min
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max and r < best_r:
                best_r = r
                best_angle = angle
            angle += scan.angle_increment

        if not math.isfinite(best_r):
            return

        marker = Marker()
        marker.header.stamp = scan.header.stamp
        marker.header.frame_id = scan.header.frame_id
        marker.ns = 'lidartest_nearest'
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = best_r * math.cos(best_angle)
        marker.pose.position.y = best_r * math.sin(best_angle)
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.12
        marker.scale.y = 0.12
        marker.scale.z = 0.12
        marker.color.r = 1.0
        marker.color.g = 0.15
        marker.color.b = 0.15
        marker.color.a = 0.95
        self._marker_pub.publish(marker)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanDisplayMuxNode()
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
