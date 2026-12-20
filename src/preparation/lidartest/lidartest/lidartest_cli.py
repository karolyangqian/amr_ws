#!/usr/bin/env python3
"""
lidartest_cli.py

Interactive operator entrypoint for preparation/lidartest:
  - Verifies front and rear LiDAR port availability
  - Launches the ROS 2 + RViz2 lidartest stack in a managed process group
  - Waits for live scan topics and logs:
      "Lidar depan connect" / "Lidar belakang connect"
  - Provides an interactive terminal menu for the operator to switch RViz view:
      1: Scan Depan (/front_scan)
      2: Scan Belakang (/rear_scan)
      3: Merge Keduanya (/scan)
  - Reminds operator how to echo obstacle coordinates via `ros2 topic echo /lidartest/obstacles`
"""

import argparse
from collections import deque
import glob
import os
import signal
import subprocess
import sys
import threading
import time
from typing import Deque, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


LOG_FILE_PATH = '/tmp/lidartest_stack.log'


def _resolve_port(preferred: str, target_serial: str) -> str:
    if os.path.exists(preferred):
        return preferred
    for tty_path in sorted(glob.glob('/sys/class/tty/ttyUSB*')):
        cur = os.path.realpath(os.path.join(tty_path, 'device'))
        for _ in range(5):
            v_file = os.path.join(cur, 'idVendor')
            p_file = os.path.join(cur, 'idProduct')
            s_file = os.path.join(cur, 'serial')
            if os.path.exists(v_file) and os.path.exists(p_file):
                try:
                    with open(v_file, 'r', encoding='utf-8') as f:
                        vendor = f.read().strip()
                    with open(p_file, 'r', encoding='utf-8') as f:
                        product = f.read().strip()
                    serial = ''
                    if os.path.exists(s_file):
                        with open(s_file, 'r', encoding='utf-8') as f:
                            serial = f.read().strip()
                    if vendor == '10c4' and product == 'ea60' and serial == target_serial:
                        return f'/dev/{os.path.basename(tty_path)}'
                except OSError:
                    pass
                break
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    return preferred


class LidarTestMonitorNode(Node):
    """Lightweight ROS 2 client node for connection monitoring and mode publishing."""

    def __init__(self, initial_mode: str) -> None:
        super().__init__('lidartest_cli_node')
        self.front_timestamps: Deque[float] = deque(maxlen=30)
        self.rear_timestamps: Deque[float] = deque(maxlen=30)
        self.latest_obstacles: str = ''
        self.current_mode: str = initial_mode

        self.create_subscription(
            LaserScan, '/front_scan', self._on_front, qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan, '/rear_scan', self._on_rear, qos_profile_sensor_data
        )
        self.create_subscription(
            String, '/lidartest/obstacles', self._on_obstacles, 10
        )

        mode_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._mode_pub = self.create_publisher(String, '/lidartest/mode', mode_qos)
        self.publish_mode(initial_mode)

    def _on_front(self, _msg: LaserScan) -> None:
        self.front_timestamps.append(time.monotonic())

    def _on_rear(self, _msg: LaserScan) -> None:
        self.rear_timestamps.append(time.monotonic())

    def _on_obstacles(self, msg: String) -> None:
        self.latest_obstacles = msg.data

    def publish_mode(self, mode: str) -> None:
        self.current_mode = mode
        self._mode_pub.publish(String(data=mode))

    @staticmethod
    def _is_alive(stamps: Deque[float], timeout_s: float = 2.0) -> bool:
        return bool(stamps) and (time.monotonic() - stamps[-1]) <= timeout_s

    @staticmethod
    def _calc_hz(stamps: Deque[float]) -> float:
        if len(stamps) < 2:
            return 0.0
        dt = stamps[-1] - stamps[0]
        return (len(stamps) - 1) / dt if dt > 0.0 else 0.0

    def front_connected(self) -> bool:
        return self._is_alive(self.front_timestamps)

    def rear_connected(self) -> bool:
        return self._is_alive(self.rear_timestamps)

    def status_lines(self) -> str:
        f_ok = self.front_connected()
        r_ok = self.rear_connected()
        f_hz = self._calc_hz(self.front_timestamps)
        r_hz = self._calc_hz(self.rear_timestamps)
        f_txt = f'Lidar depan connect ({f_hz:.1f} Hz)' if f_ok else 'Lidar depan BELUM connect'
        r_txt = f'Lidar belakang connect ({r_hz:.1f} Hz)' if r_ok else 'Lidar belakang BELUM connect'
        return f'  - {f_txt}\n  - {r_txt}'


def _print_menu(current_mode: str) -> None:
    mode_label = {
        'front': '1: Scan Depan (/front_scan)',
        'rear': '2: Scan Belakang (/rear_scan)',
        'merge': '3: Merge Keduanya (/scan)',
    }.get(current_mode, current_mode)
    print('\n==================================================')
    print('  PREPARATION / LIDARTEST - MENU OPERATOR RVIZ')
    print(f'  Mode aktif saat ini : {mode_label}')
    print('==================================================')
    print('  [1] Tampilkan Scan Depan saja    (/front_scan)')
    print('  [2] Tampilkan Scan Belakang saja (/rear_scan)')
    print('  [3] Tampilkan Merge Keduanya     (/scan)')
    print('  [s] Cek status koneksi LiDAR')
    print('  [o] Tampilkan koordinat obstacle (snapshot)')
    print('  [l] Tampilkan 25 baris terakhir log launch')
    print('  [q] Keluar & hentikan seluruh sistem')
    print('--------------------------------------------------')
    print('  Info: Untuk pantau real-time di terminal lain:')
    print('        ros2 topic echo /lidartest/obstacles')
    print('==================================================')


def _tail_log(path: str, lines: int = 25) -> str:
    if not os.path.exists(path):
        return '(log belum tersedia)'
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        data = f.readlines()
    return ''.join(data[-lines:])


def _terminate_proc_group(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGINT)
        for _ in range(30):
            if proc.poll() is not None:
                return
            time.sleep(0.1)
        os.killpg(pgid, signal.SIGTERM)
        for _ in range(15):
            if proc.poll() is not None:
                return
            time.sleep(0.1)
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def main() -> int:
    parser = argparse.ArgumentParser(description='AMR Preparation LiDAR Test CLI (RViz2)')
    parser.add_argument('--front-port', default='/dev/amr_lidar_front')
    parser.add_argument('--rear-port', default='/dev/amr_lidar_rear')
    parser.add_argument('--mode', default='merge', choices=['front', 'rear', 'merge'])
    parser.add_argument('--no-rviz', action='store_true')
    parser.add_argument('--no-hardware', action='store_true')
    args, _unknown = parser.parse_known_args()

    front_port = _resolve_port(args.front_port, '0001')
    rear_port = _resolve_port(args.rear_port, '0002')

    print('==================================================')
    print('  PREPARATION / LIDARTEST - CEK HARDWARE AWAL')
    print('==================================================')
    print(
        f'  Port LiDAR depan   : {front_port} '
        f'({"TERDETEKSI" if os.path.exists(front_port) else "TIDAK DITEMUKAN"})'
    )
    print(
        f'  Port LiDAR belakang: {rear_port} '
        f'({"TERDETEKSI" if os.path.exists(rear_port) else "TIDAK DITEMUKAN"})'
    )
    print(f'  Log lengkap stack  : {LOG_FILE_PATH}')
    print('Memulai ROS 2 driver, scan merger, dan RViz2...')

    launch_cmd = [
        'ros2', 'launch', 'lidartest', 'lidartest.launch.py',
        f'front_lidar_port:={front_port}',
        f'rear_lidar_port:={rear_port}',
        f'mode:={args.mode}',
        f'use_rviz:={"false" if args.no_rviz else "true"}',
        f'use_hardware:={"false" if args.no_hardware else "true"}',
    ]

    log_file = open(LOG_FILE_PATH, 'w', encoding='utf-8')
    launch_proc = subprocess.Popen(
        launch_cmd,
        stdout=log_file,
        stderr=subprocess.STDOUT,
        stdin=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )

    rclpy.init()
    monitor = LidarTestMonitorNode(args.mode)
    spin_thread = threading.Thread(target=rclpy.spin, args=(monitor,), daemon=True)
    spin_thread.start()

    try:
        # Wait up to 7 seconds for both physical LiDARs to initialize and stream scans
        deadline = time.monotonic() + 7.0
        announced_front = False
        announced_rear = False
        print('\nMenunggu koneksi kedua LiDAR...')
        while time.monotonic() < deadline and launch_proc.poll() is None:
            if not announced_front and monitor.front_connected():
                print('  [OK] Lidar depan connect')
                announced_front = True
            if not announced_rear and monitor.rear_connected():
                print('  [OK] Lidar belakang connect')
                announced_rear = True
            if announced_front and announced_rear:
                break
            time.sleep(0.25)

        if not announced_front:
            print('  [WARN] Lidar depan BELUM connect (cek USB/kabel atau pilih [l] untuk log)')
        if not announced_rear:
            print('  [WARN] Lidar belakang BELUM connect (cek USB/kabel atau pilih [l] untuk log)')

        _print_menu(monitor.current_mode)

        while launch_proc.poll() is None:
            try:
                choice = input('\nPilih menu [1/2/3/s/o/l/q]: ').strip().lower()
            except EOFError:
                while launch_proc.poll() is None:
                    time.sleep(1.0)
                break

            if choice == '1':
                monitor.publish_mode('front')
                print('>> Tampilan RViz & obstacle report diubah ke: [1] SCAN DEPAN (/front_scan)')
            elif choice == '2':
                monitor.publish_mode('rear')
                print('>> Tampilan RViz & obstacle report diubah ke: [2] SCAN BELAKANG (/rear_scan)')
            elif choice == '3':
                monitor.publish_mode('merge')
                print('>> Tampilan RViz & obstacle report diubah ke: [3] MERGE KEDUANYA (/scan)')
            elif choice == 's':
                print('\n[STATUS KONEKSI LIDAR]')
                print(monitor.status_lines())
            elif choice == 'o':
                print('\n[SNAPSHOT KOORDINAT OBSTACLE]')
                print(monitor.latest_obstacles or '(belum ada data obstacle)')
            elif choice == 'l':
                print(f'\n[25 BARIS TERAKHIR {LOG_FILE_PATH}]')
                print(_tail_log(LOG_FILE_PATH, 25))
            elif choice == 'q':
                print('Menghentikan lidartest...')
                break
            elif choice == '':
                _print_menu(monitor.current_mode)
            else:
                print(f'Pilihan "{choice}" tidak dikenal. Gunakan 1, 2, 3, s, o, l, atau q.')

        if launch_proc.poll() is not None:
            print(f'\n[WARN] Proses ros2 launch berhenti (exit code {launch_proc.returncode}).')
            print(_tail_log(LOG_FILE_PATH, 25))
    except KeyboardInterrupt:
        print('\nDihentikan oleh user (Ctrl+C).')
    finally:
        _terminate_proc_group(launch_proc)
        log_file.close()
        monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == '__main__':
    sys.exit(main())
