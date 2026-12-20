#!/usr/bin/env python3
"""
follow_route_env.py
===================
Environment interaktif `follow_route` untuk AMR (Gazebo Simulation & Live SLAM):
1. Menerima peta `/map` otomatis dari Gazebo (`map_server`) maupun `slam_toolbox`.
2. Auto-generate graph ortogonal kaku (90° lurus vertikal/horizontal) + tampil live di RViz.
3. Pemilihan Tempat Perhentian (Station) secara hybrid (klik `Publish Point` di RViz atau ketik ID di terminal).
4. Menampilkan hingga 3 alternatif jalur kaku antar-Station di RViz & terminal -> user pilih 1 jalur resmi.
5. Mengunci graph pilihan ke GeoJSON & me-load live ke `nav2_route` (`/route_server/set_route_graph`) sebagai Global Path,
   sementara `controller_server` (`DWBLocalPlanner` + `local_costmap`) menjaga Local Path (menghindari obstacle lalu kembali ke graph).
6. Pendefinisian posisi awal (Initial Pose) cukup dilakukan 1 kali per sesi hidup Gazebo/Nav2.
"""

import json
import math
import os
import subprocess
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputeRoute, FollowPath
from nav2_msgs.srv import ClearEntireCostmap, SetRouteGraph
from nav_msgs.msg import OccupancyGrid, Path
from rosgraph_msgs.msg import Clock
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Izinkan import graph_generator baik saat di-run via `ros2 run` maupun langsung via `python3`
try:
    from amr_navigation.graph_generator import (
        build_densified_segment_points,
        compute_safe_extension_dist,
        export_locked_geojson,
        extract_route_corners,
        find_k_orthogonal_routes,
        find_nearest_graph_node,
        generate_orthogonal_graph,
        load_yaml_map_to_arrays,
        normalize_angle,
        occupancy_grid_msg_to_arrays,
        trim_corners_from_robot_pose,
    )
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from graph_generator import (  # type: ignore
        build_densified_segment_points,
        compute_safe_extension_dist,
        export_locked_geojson,
        extract_route_corners,
        find_k_orthogonal_routes,
        find_nearest_graph_node,
        generate_orthogonal_graph,
        load_yaml_map_to_arrays,
        normalize_angle,
        occupancy_grid_msg_to_arrays,
        trim_corners_from_robot_pose,
    )


SESSION_STATE_FILE = '/tmp/amr_follow_route_session.json'

# Warna kandidat rute di RViz: Hijau, Oranye, Magenta
CANDIDATE_COLORS = [
    (0.10, 0.95, 0.25, 'HIJAU'),
    (1.00, 0.60, 0.05, 'ORANYE'),
    (0.95, 0.20, 0.90, 'MAGENTA'),
]


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def resolve_default_config_dir() -> str:
    """Utamakan folder src workspace jika ada agar hasil simpan persisten di repo."""
    ws_candidates = [
        os.path.expanduser('~/Documents/rein_amr/amr_ws/src/subsystems/amr_navigation/config'),
        os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'config')),
    ]
    for c in ws_candidates:
        if os.path.isdir(c):
            return c
    try:
        return os.path.join(get_package_share_directory('amr_navigation'), 'config')
    except Exception:
        return os.getcwd()


def get_nav_stack_signature() -> str:
    """
    Ambil signature unik proses Nav2/SLAM/Gazebo yang sedang berjalan.
    Selama seluruh program Gazebo & Nav2 belum di-close, signature ini tetap sama.
    Ketika seluruh stack di-close lalu dijalankan ulang, PID/start-time berubah.
    """
    targets = ['controller_server', 'route_server', 'amcl', 'slam_toolbox']
    sigs = []
    for name in targets:
        try:
            out = subprocess.check_output(['pgrep', '-f', name], text=True).strip()
            pids = [p.strip() for p in out.splitlines() if p.strip().isdigit()]
            if pids:
                pid = pids[0]
                stat_path = f'/proc/{pid}/stat'
                if os.path.exists(stat_path):
                    with open(stat_path, 'r', encoding='utf-8') as f:
                        fields = f.read().split()
                    # fields[21] adalah starttime proses sejak boot kernel
                    sigs.append(f'{name}:{pid}:{fields[21]}')
        except Exception:
            continue
    return '|'.join(sigs) if sigs else 'standalone'


def detect_sim_time_active(timeout_sec: float = 2.5) -> bool:
    """Deteksi otomatis apakah /clock aktif (Gazebo simulation) sebelum membuat node utama."""
    probe = rclpy.create_node('_follow_route_clock_probe')
    got_clock = [False]
    sub = probe.create_subscription(Clock, '/clock', lambda _msg: got_clock.__setitem__(0, True), 10)
    try:
        deadline = time.time() + timeout_sec
        while time.time() < deadline and rclpy.ok():
            if got_clock[0] or probe.count_publishers('/clock') > 0:
                return True
            rclpy.spin_once(probe, timeout_sec=0.05)
        return False
    finally:
        probe.destroy_subscription(sub)
        probe.destroy_node()


class FollowRouteEnvironment(Node):

    def __init__(self, use_sim_time_override=None, start_cli: bool = True):
        overrides = []
        if use_sim_time_override is not None:
            overrides.append(
                Parameter('use_sim_time', Parameter.Type.BOOL, bool(use_sim_time_override))
            )
        super().__init__('follow_route_env', parameter_overrides=overrides)

        self.declare_parameter('grid_spacing', 1.5)
        self.declare_parameter('min_clearance', 0.52)
        self.declare_parameter('max_alternatives', 3)
        self.declare_parameter('map_yaml_fallback', '')

        self.grid_spacing = float(self.get_parameter('grid_spacing').value)
        self.min_clearance = float(self.get_parameter('min_clearance').value)
        self.max_alternatives = int(self.get_parameter('max_alternatives').value)
        self.map_yaml_fallback = str(self.get_parameter('map_yaml_fallback').value)

        cfg_dir = resolve_default_config_dir()
        self.locked_geojson_path = os.path.join(cfg_dir, 'follow_route_locked.geojson')
        self.locked_meta_path = os.path.join(cfg_dir, 'follow_route_locked.stations.json')

        # State Peta & Graph
        self._lock = threading.Lock()
        self.latest_map_msg = None
        self.map_received_event = threading.Event()
        self.initial_pose_clicked_event = threading.Event()

        # Mode visualisasi RViz: 'base_select', 'candidate_preview', 'locked_operational'
        self.viz_mode = 'base_select'
        self.base_graph = {'nodes': {}, 'adj': {}, 'edges': []}
        self.stations = []           # [{'station_id', 'name', 'base_node_id', 'x', 'y'}]
        self.selected_routes = []    # [{'from_station', 'to_station', 'bidirectional', 'node_ids'}]
        self.candidate_routes = []   # list hasil find_k_orthogonal_routes untuk preview RViz
        self.locked_meta = None      # hasil export_locked_geojson / load .stations.json
        self.locked_geojson_data = None

        # Callback klik RViz (/clicked_point) hanya aktif saat fase pilih station
        self.accept_rviz_station_clicks = False

        # TF Buffer & Listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # QoS Transient Local untuk /map (kompatibel map_server & slam_toolbox) serta Marker RViz
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        volatile_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.map_sub_latched = self.create_subscription(
            OccupancyGrid, '/map', self._on_map, latched_qos
        )
        self.map_sub_volatile = self.create_subscription(
            OccupancyGrid, '/map', self._on_map, volatile_qos
        )
        self.clicked_sub = self.create_subscription(
            PointStamped, '/clicked_point', self._on_clicked_point, 10
        )
        self.initpose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self._on_initialpose_msg, 10
        )

        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_vel_nav_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/follow_route/markers', latched_qos)
        self.global_path_pub = self.create_publisher(Path, '/follow_route/global_path', latched_qos)

        # Clients ke Nav2 Route Server, Costmap, & Controller Server
        self.set_graph_client_ns = self.create_client(SetRouteGraph, '/route_server/set_route_graph')
        self.set_graph_client_root = self.create_client(SetRouteGraph, '/set_route_graph')
        self.clear_local_costmap_client = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'
        )
        self.compute_route_client = ActionClient(self, ComputeRoute, '/compute_route')
        self.follow_path_client = ActionClient(self, FollowPath, '/follow_path')

        # Refresh marker periodik agar RViz yang dibuka belakangan selalu sinkron
        self.marker_timer = self.create_timer(2.0, self.publish_visualization)

        # Jalankan CLI di background thread agar executor ROS tetap responsif
        self.cli_thread = None
        if start_cli:
            self.cli_thread = threading.Thread(target=self.cli_main_loop, daemon=True)
            self.cli_thread.start()

    # ==================================================================
    # CALLBACKS ROS 2
    # ==================================================================

    def _on_map(self, msg: OccupancyGrid):
        with self._lock:
            self.latest_map_msg = msg
        self.map_received_event.set()

    def _on_initialpose_msg(self, _msg: PoseWithCovarianceStamped):
        self.initial_pose_clicked_event.set()

    def _on_clicked_point(self, msg: PointStamped):
        if not self.accept_rviz_station_clicks:
            return
        with self._lock:
            nodes = self.base_graph.get('nodes', {})
            if not nodes:
                return
            nid, dist = find_nearest_graph_node(nodes, msg.point.x, msg.point.y, max_dist=3.5)
            if nid is None:
                print(f'\n[!] Titik klik ({msg.point.x:.2f}, {msg.point.y:.2f}) terlalu jauh dari graph ({dist:.2f}m).')
                return

            for st in self.stations:
                if st['base_node_id'] == nid:
                    print(f'\n[i] Node {nid} sudah terdaftar sebagai [S{st["station_id"]}] {st["name"]}.')
                    return

            sid = len(self.stations)
            default_label = chr(ord('A') + sid) if sid < 26 else str(sid)
            st_entry = {
                'station_id': sid,
                'name': f'Station_{default_label}',
                'base_node_id': nid,
                'x': nodes[nid]['x'],
                'y': nodes[nid]['y'],
            }
            self.stations.append(st_entry)

        self.publish_visualization()
        print(
            f'\n[✓ RViz Click] Ditambahkan [S{st_entry["station_id"]}] {st_entry["name"]} '
            f'pada Node {nid} ({st_entry["x"]:.2f}, {st_entry["y"]:.2f}) [snap={dist:.2f}m]'
        )
        print('Pilih Station lagi (klik RViz / ketik ID node), [u]=undo, [l]=list, [d]=selesai: ', end='', flush=True)

    # ==================================================================
    # HELPER TF & INITIAL POSE SESSION
    # ==================================================================

    def get_robot_pose_map(self, timeout_sec=0.8):
        """Ambil pose (x, y, yaw) robot saat ini di frame `map`."""
        deadline = time.time() + timeout_sec
        while time.time() < deadline and rclpy.ok():
            for base_frame in ('base_footprint', 'base_link'):
                try:
                    tf = self.tf_buffer.lookup_transform('map', base_frame, rclpy.time.Time())
                    x = tf.transform.translation.x
                    y = tf.transform.translation.y
                    yaw = quat_to_yaw(tf.transform.rotation)
                    return x, y, yaw
                except Exception:
                    pass
            time.sleep(0.1)
        return None

    def publish_initial_pose(self, x: float, y: float, yaw_rad: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        _, _, qz, qw = yaw_to_quat(yaw_rad)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # Covariance moderat standar AMCL
        cov = [0.0] * 36
        cov[0] = 0.15
        cov[7] = 0.15
        cov[35] = 0.05
        msg.pose.covariance = cov
        self.initpose_pub.publish(msg)

    def is_session_pose_initialized(self) -> bool:
        sig = get_nav_stack_signature()
        if sig == 'standalone':
            return False
        if not os.path.exists(SESSION_STATE_FILE):
            return False
        try:
            with open(SESSION_STATE_FILE, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if data.get('stack_signature') == sig and data.get('pose_initialized', False):
                return self.get_robot_pose_map(timeout_sec=1.2) is not None
        except Exception:
            pass
        return False

    def mark_session_pose_initialized(self):
        sig = get_nav_stack_signature()
        try:
            with open(SESSION_STATE_FILE, 'w', encoding='utf-8') as f:
                json.dump({
                    'stack_signature': sig,
                    'pose_initialized': True,
                    'timestamp': time.time(),
                }, f, indent=2)
        except Exception as exc:
            self.get_logger().warn(f'Gagal menyimpan session state: {exc}')

    def ensure_initial_pose_once(self):
        """
        Pastikan posisi awal robot didefinisikan 1x saja di awal sesi hidup Gazebo/Nav2.
        Jika sudah pernah didefinisikan selama stack belum ditutup, otomatis dilewati.
        """
        if self.is_session_pose_initialized():
            pose = self.get_robot_pose_map(timeout_sec=1.0)
            if pose is not None:
                print(
                    f'\n[✓] Posisi awal robot sudah terdefinisi di sesi aktif ini: '
                    f'x={pose[0]:.2f}, y={pose[1]:.2f}, yaw={math.degrees(pose[2]):.1f}° (tidak perlu set ulang).'
                )
                return

        # Cek apakah slam_toolbox sedang aktif (SLAM otomatis memiliki pose awal di origin SLAM)
        node_names = self.get_node_names()
        slam_active = any('slam_toolbox' in n for n in node_names)

        print('\n======================================================')
        print('   DEFINISI POSISI AWAL ROBOT (1X SAJA PER SESI)')
        print('======================================================')
        pose = self.get_robot_pose_map(timeout_sec=1.5)
        if pose is not None:
            print(
                f'TF saat ini terdeteksi di: x={pose[0]:.2f} m, y={pose[1]:.2f} m, '
                f'yaw={math.degrees(pose[2]):.1f}°'
            )
        else:
            print('TF map -> base_footprint belum aktif (menunggu initial pose AMCL/SLAM).')

        if slam_active and pose is not None:
            print('[i] Mode SLAM terdeteksi aktif. Tekan [Enter] untuk memakai posisi SLAM saat ini,')
            print('    atau ketik "m" untuk input manual (x y yaw_deg):')
        else:
            print('Pilih cara mendefinisikan posisi awal robot:')
            print('  [Enter] Pakai posisi TF sekarang / tunggu klik "2D Pose Estimate" di RViz')
            print('  [m]     Input koordinat manual (x y yaw_deg)')
            if self.locked_meta and self.locked_meta.get('stations'):
                print('  [s]     Set posisi awal tepat di salah satu Station')

        choice = input('Pilihan [Enter/m/s]: ').strip().lower()

        if choice == 'm':
            raw = input('Masukkan x y yaw_derajat (contoh: 0.0 0.0 0): ').strip().split()
            if len(raw) >= 2:
                x = float(raw[0])
                y = float(raw[1])
                yaw_deg = float(raw[2]) if len(raw) >= 3 else 0.0
                self.publish_initial_pose(x, y, math.radians(yaw_deg))
                time.sleep(0.8)
        elif choice == 's' and self.locked_meta and self.locked_meta.get('stations'):
            for st in self.locked_meta['stations']:
                print(f'  S{st["station_id"]}: {st["name"]} ({st["x"]:.2f}, {st["y"]:.2f})')
            sid_raw = input('Masukkan nomor Station awal (contoh: 0) dan yaw_derajat [opsional]: ').strip().split()
            if sid_raw:
                sid = int(sid_raw[0].lstrip('sS'))
                yaw_deg = float(sid_raw[1]) if len(sid_raw) > 1 else 0.0
                matched = [s for s in self.locked_meta['stations'] if s['station_id'] == sid]
                if matched:
                    self.publish_initial_pose(matched[0]['x'], matched[0]['y'], math.radians(yaw_deg))
                    time.sleep(0.8)
        else:
            pose = self.get_robot_pose_map(timeout_sec=1.0)
            if pose is None:
                print('Silakan klik tombol "2D Pose Estimate" pada peta di RViz sekarang...')
                self.initial_pose_clicked_event.clear()
                while rclpy.ok():
                    if self.initial_pose_clicked_event.wait(timeout=0.5):
                        time.sleep(0.6)
                    if self.get_robot_pose_map(timeout_sec=0.5) is not None:
                        break

        final_pose = self.get_robot_pose_map(timeout_sec=2.0)
        if final_pose is not None:
            self.mark_session_pose_initialized()
            print(
                f'[✓] Posisi awal robot dikunci untuk sesi ini: '
                f'x={final_pose[0]:.2f}, y={final_pose[1]:.2f}, yaw={math.degrees(final_pose[2]):.1f}°'
            )
        else:
            print('[!] Peringatan: TF map -> base_footprint belum terbaca. Pastikan AMCL/SLAM & EKF berjalan.')

    # ==================================================================
    # VISUALISASI RVIZ (/follow_route/markers)
    # ==================================================================

    def publish_visualization(self):
        with self._lock:
            mode = self.viz_mode
            base_nodes = dict(self.base_graph.get('nodes', {}))
            base_edges = list(self.base_graph.get('edges', []))
            stations = list(self.stations)
            candidates = list(self.candidate_routes)
            locked_meta = self.locked_meta
            locked_geo = self.locked_geojson_data

        ma = MarkerArray()
        now_msg = self.get_clock().now().to_msg()

        clear_m = Marker()
        clear_m.header.frame_id = 'map'
        clear_m.header.stamp = now_msg
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        if mode in ('base_select', 'candidate_preview') and base_nodes:
            # 1. Garis Grid Ortogonal Dasar
            edge_line = Marker()
            edge_line.header.frame_id = 'map'
            edge_line.header.stamp = now_msg
            edge_line.ns = 'base_grid_edges'
            edge_line.id = 1
            edge_line.type = Marker.LINE_LIST
            edge_line.action = Marker.ADD
            edge_line.scale.x = 0.035
            edge_line.pose.orientation.w = 1.0
            alpha_base = 0.35 if mode == 'candidate_preview' else 0.70
            edge_line.color = ColorRGBA(r=0.45, g=0.75, b=0.95, a=alpha_base)

            for u, v in base_edges:
                nu, nv = base_nodes[u], base_nodes[v]
                edge_line.points.append(Point(x=nu['x'], y=nu['y'], z=0.03))
                edge_line.points.append(Point(x=nv['x'], y=nv['y'], z=0.03))
            ma.markers.append(edge_line)

            # 2. Titik Node & ID (hanya tampilkan penuh saat memilih station agar tidak ramai)
            station_nids = {s['base_node_id'] for s in stations}
            for nid, nd in base_nodes.items():
                if nid in station_nids:
                    continue
                sp = Marker()
                sp.header.frame_id = 'map'
                sp.header.stamp = now_msg
                sp.ns = 'base_grid_nodes'
                sp.id = nid
                sp.type = Marker.SPHERE
                sp.action = Marker.ADD
                sp.pose.position.x = nd['x']
                sp.pose.position.y = nd['y']
                sp.pose.position.z = 0.04
                sp.pose.orientation.w = 1.0
                sp.scale.x = 0.14
                sp.scale.y = 0.14
                sp.scale.z = 0.14
                sp.color = ColorRGBA(r=0.75, g=0.85, b=0.95, a=alpha_base)
                ma.markers.append(sp)

                if mode == 'base_select':
                    txt = Marker()
                    txt.header.frame_id = 'map'
                    txt.header.stamp = now_msg
                    txt.ns = 'base_node_ids'
                    txt.id = nid
                    txt.type = Marker.TEXT_VIEW_FACING
                    txt.action = Marker.ADD
                    txt.pose.position.x = nd['x']
                    txt.pose.position.y = nd['y']
                    txt.pose.position.z = 0.24
                    txt.pose.orientation.w = 1.0
                    txt.scale.z = 0.18
                    txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.90)
                    txt.text = str(nid)
                    ma.markers.append(txt)

            # 3. Kandidat Jalur (Hijau, Oranye, Magenta)
            if mode == 'candidate_preview' and candidates:
                for idx, cand in enumerate(candidates):
                    cr, cg, cb, cname = CANDIDATE_COLORS[idx % len(CANDIDATE_COLORS)]
                    z_off = 0.08 + 0.025 * idx
                    lm = Marker()
                    lm.header.frame_id = 'map'
                    lm.header.stamp = now_msg
                    lm.ns = 'candidate_routes'
                    lm.id = idx + 1
                    lm.type = Marker.LINE_STRIP
                    lm.action = Marker.ADD
                    lm.scale.x = 0.09
                    lm.pose.orientation.w = 1.0
                    lm.color = ColorRGBA(r=cr, g=cg, b=cb, a=0.95)
                    for cx, cy in cand['coords']:
                        lm.points.append(Point(x=cx, y=cy, z=z_off))
                    ma.markers.append(lm)

                    # Label di tengah jalur kandidat
                    mid = cand['coords'][len(cand['coords']) // 2]
                    lbl = Marker()
                    lbl.header.frame_id = 'map'
                    lbl.header.stamp = now_msg
                    lbl.ns = 'candidate_labels'
                    lbl.id = idx + 1
                    lbl.type = Marker.TEXT_VIEW_FACING
                    lbl.action = Marker.ADD
                    lbl.pose.position.x = mid[0]
                    lbl.pose.position.y = mid[1] + 0.18 * idx
                    lbl.pose.position.z = 0.45 + 0.12 * idx
                    lbl.pose.orientation.w = 1.0
                    lbl.scale.z = 0.24
                    lbl.color = ColorRGBA(r=cr, g=cg, b=cb, a=1.0)
                    lbl.text = f'Jalur {cand["rank"]} ({cname}: {cand["distance_m"]:.1f}m)'
                    ma.markers.append(lbl)

            # 4. Marker Station Terpilih
            self._append_station_markers(ma, stations, now_msg)

        elif mode == 'locked_operational' and locked_meta:
            # Tampilkan jalur resmi yang dikunci + Station selama robot beroperasi
            if locked_geo:
                op_line = Marker()
                op_line.header.frame_id = 'map'
                op_line.header.stamp = now_msg
                op_line.ns = 'locked_route_edges'
                op_line.id = 1
                op_line.type = Marker.LINE_LIST
                op_line.action = Marker.ADD
                op_line.scale.x = 0.075
                op_line.pose.orientation.w = 1.0
                op_line.color = ColorRGBA(r=0.0, g=0.88, b=1.0, a=0.95)

                for feat in locked_geo.get('features', []):
                    geom = feat.get('geometry', {})
                    if geom.get('type') == 'MultiLineString':
                        for seg in geom.get('coordinates', []):
                            if len(seg) >= 2:
                                op_line.points.append(Point(x=float(seg[0][0]), y=float(seg[0][1]), z=0.05))
                                op_line.points.append(Point(x=float(seg[-1][0]), y=float(seg[-1][1]), z=0.05))
                ma.markers.append(op_line)

            self._append_station_markers(ma, locked_meta.get('stations', []), now_msg)

        self.marker_pub.publish(ma)

    def _append_station_markers(self, ma: MarkerArray, stations_list: list, now_msg):
        for st in stations_list:
            sid = int(st['station_id'])
            sx, sy = float(st['x']), float(st['y'])

            cyl = Marker()
            cyl.header.frame_id = 'map'
            cyl.header.stamp = now_msg
            cyl.ns = 'stations'
            cyl.id = sid
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = sx
            cyl.pose.position.y = sy
            cyl.pose.position.z = 0.12
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 0.36
            cyl.scale.y = 0.36
            cyl.scale.z = 0.24
            cyl.color = ColorRGBA(r=1.0, g=0.82, b=0.05, a=0.98)
            ma.markers.append(cyl)

            txt = Marker()
            txt.header.frame_id = 'map'
            txt.header.stamp = now_msg
            txt.ns = 'station_labels'
            txt.id = sid
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = sx
            txt.pose.position.y = sy
            txt.pose.position.z = 0.45
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.26
            txt.color = ColorRGBA(r=1.0, g=0.95, b=0.35, a=1.0)
            txt.text = f'[S{sid}] {st["name"]}'
            ma.markers.append(txt)

    # ==================================================================
    # INTEGRASI NAV2 ROUTE SERVER & FOLLOW PATH
    # ==================================================================

    def reload_route_server_graph(self, geojson_filepath: str) -> bool:
        """Panggil service SetRouteGraph di route_server secara live tanpa restart Nav2."""
        client = None
        if self.set_graph_client_ns.wait_for_service(timeout_sec=2.0):
            client = self.set_graph_client_ns
        elif self.set_graph_client_root.wait_for_service(timeout_sec=1.5):
            client = self.set_graph_client_root

        if client is None:
            self.get_logger().warn(
                'Service SetRouteGraph belum tersedia (pastikan route_server aktif).'
            )
            return False

        req = SetRouteGraph.Request()
        req.graph_filepath = os.path.abspath(geojson_filepath)

        done_evt = threading.Event()
        holder = {'ok': False}

        def _cb(fut):
            try:
                res = fut.result()
                holder['ok'] = bool(res.success)
            except Exception as exc:
                self.get_logger().error(f'SetRouteGraph gagal: {exc}')
            finally:
                done_evt.set()

        fut = client.call_async(req)
        fut.add_done_callback(_cb)
        done_evt.wait(timeout=5.0)
        return holder['ok']

    def compute_graph_route(self, start_geojson_id: int, goal_geojson_id: int):
        """Minta Global Path dari `route_server` (/compute_route) murni dari graph."""
        if not self.compute_route_client.wait_for_server(timeout_sec=4.0):
            print('[!] Action server `/compute_route` tidak ditemukan! Pastikan `navigation.launch.py` berjalan.')
            return None

        goal = ComputeRoute.Goal()
        goal.start_id = int(start_geojson_id)
        goal.goal_id = int(goal_geojson_id)
        goal.use_start = True
        goal.use_poses = False

        done_evt = threading.Event()
        out = {'result': None, 'status': None}

        def _goal_resp_cb(fut):
            gh = fut.result()
            if not gh or not gh.accepted:
                done_evt.set()
                return
            rf = gh.get_result_async()
            rf.add_done_callback(_res_cb)

        def _res_cb(fut):
            wrapped = fut.result()
            out['status'] = wrapped.status
            out['result'] = wrapped.result
            done_evt.set()

        send_fut = self.compute_route_client.send_goal_async(goal)
        send_fut.add_done_callback(_goal_resp_cb)
        done_evt.wait(timeout=8.0)

        if out['status'] != GoalStatus.STATUS_SUCCEEDED or out['result'] is None:
            return None
        return out['result']

    def _dense_tuples_to_path_msg(self, dense_tuples) -> Path:
        zero_stamp = RosTime(sec=0, nanosec=0)
        out_path = Path()
        out_path.header.frame_id = 'map'
        out_path.header.stamp = zero_stamp
        for px, py, yaw in dense_tuples:
            _, _, qz, qw = yaw_to_quat(yaw)
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = zero_stamp
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.position.z = 0.0
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            out_path.poses.append(ps)
        return out_path

    def build_oriented_global_path(self, raw_path: Path, prepend_robot_pose=True) -> Path:
        """Konversi raw Path menjadi Path berorientasi tangen dengan stamp aman."""
        pts = [(p.pose.position.x, p.pose.position.y) for p in raw_path.poses]
        if not pts:
            return raw_path

        if prepend_robot_pose:
            rpose = self.get_robot_pose_map(timeout_sec=0.6)
            if rpose is not None:
                rx, ry, _ = rpose
                d0 = math.hypot(pts[0][0] - rx, pts[0][1] - ry)
                if 0.12 < d0 <= 2.0:
                    n_steps = max(2, int(math.ceil(d0 / 0.10)))
                    bridge_pts = [
                        (rx + (k / n_steps) * (pts[0][0] - rx), ry + (k / n_steps) * (pts[0][1] - ry))
                        for k in range(n_steps)
                    ]
                    pts = bridge_pts + pts

        dense_tuples = []
        last_yaw = 0.0
        for i, (px, py) in enumerate(pts):
            if i + 1 < len(pts):
                dx = pts[i + 1][0] - px
                dy = pts[i + 1][1] - py
                if math.hypot(dx, dy) > 1e-4:
                    last_yaw = math.atan2(dy, dx)
            dense_tuples.append((px, py, last_yaw))
        return self._dense_tuples_to_path_msg(dense_tuples)

    def _publish_velocity(self, linear_x: float = 0.0, angular_z: float = 0.0):
        """
        Kirim kecepatan melalui `/cmd_vel_nav` (masuk ke `velocity_smoother`) bila tersedia
        agar tidak bentrok dengan publisher `velocity_smoother` pada `/cmd_vel`.
        """
        tw = Twist()
        tw.linear.x = float(linear_x)
        tw.angular.z = float(angular_z)
        if self.cmd_vel_nav_pub.get_subscription_count() > 0:
            self.cmd_vel_nav_pub.publish(tw)
        else:
            self.cmd_vel_pub.publish(tw)

    def stop_robot(self, settle_sec: float = 0.35):
        """Pastikan robot berhenti penuh (linear=0, angular=0) sebelum/sesudah segmen."""
        end_t = time.time() + settle_sec
        while time.time() < end_t and rclpy.ok():
            self._publish_velocity(0.0, 0.0)
            time.sleep(0.05)

    def clear_local_costmap(self):
        if self.clear_local_costmap_client.wait_for_service(timeout_sec=0.8):
            req = ClearEntireCostmap.Request()
            self.clear_local_costmap_client.call_async(req)
            time.sleep(0.20)

    def rotate_in_place_to_heading(self, target_yaw: float, label_desc: str = '') -> bool:
        """
        Berhenti penuh, lalu putar di tempat secara closed-loop terhadap TF `map -> base_footprint`
        melalui `/cmd_vel_nav` (`velocity_smoother`) dengan pengereman halus hingga error < 2.3°
        (di bawah threshold `angular_dist_threshold: 0.10 rad` milik RotationShimController).
        """
        self.stop_robot(settle_sec=0.35)
        rpose = self.get_robot_pose_map(timeout_sec=0.8)
        if rpose is None:
            return False

        yaw_err = normalize_angle(target_yaw - rpose[2])
        if abs(yaw_err) <= 0.045:
            return True

        print(
            f'  [↻] Stop & Putar di tempat ({label_desc}): '
            f'{math.degrees(rpose[2]):.1f}° -> {math.degrees(target_yaw):.1f}° '
            f'(delta {math.degrees(yaw_err):+.1f}°)...'
        )

        # Timeout longgar (45s wall-clock) agar putaran 180° tetap tuntas walau RTF Gazebo rendah
        deadline = time.time() + 45.0
        aligned_ticks = 0
        while time.time() < deadline and rclpy.ok():
            rp = self.get_robot_pose_map(timeout_sec=0.3)
            if rp is None:
                time.sleep(0.05)
                continue

            rem = normalize_angle(target_yaw - rp[2])
            if abs(rem) <= 0.038:
                aligned_ticks += 1
                self._publish_velocity(0.0, 0.0)
                if aligned_ticks >= 3:
                    self.stop_robot(settle_sec=0.25)
                    return True
                time.sleep(0.05)
                continue

            aligned_ticks = 0
            # Profil pengereman akar kuadrat (v = sqrt(2*a*d)) sesuai decel velocity_smoother (0.5 rad/s^2)
            brake_spd = math.sqrt(2.0 * 0.40 * abs(rem)) * 0.85
            spd = max(0.055, min(0.50, brake_spd))
            self._publish_velocity(0.0, spd if rem > 0.0 else -spd)
            time.sleep(0.05)

        self.stop_robot(settle_sec=0.30)
        rp_final = self.get_robot_pose_map(timeout_sec=0.5)
        if rp_final is not None:
            return abs(normalize_angle(target_yaw - rp_final[2])) <= 0.10
        return False

    def _creep_to_point(self, tx: float, ty: float, max_duration: float = 4.0) -> bool:
        """Merapat lurus jarak pendek (< 0.30m) ketika berada di dekat dinding tanpa perpanjangan."""
        rp0 = self.get_robot_pose_map(timeout_sec=0.5)
        if rp0 is None:
            return False
        if math.hypot(tx - rp0[0], ty - rp0[1]) <= 0.15:
            return True
        aim_yaw = math.atan2(ty - rp0[1], tx - rp0[0])
        self.rotate_in_place_to_heading(aim_yaw, 'Fine Approach')

        deadline = time.time() + max_duration
        prev_d = float('inf')
        while time.time() < deadline and rclpy.ok():
            rp = self.get_robot_pose_map(timeout_sec=0.3)
            if rp is None:
                break
            dx, dy = tx - rp[0], ty - rp[1]
            d = math.hypot(dx, dy)
            if d <= 0.14 or d > prev_d + 0.03:
                self.stop_robot(settle_sec=0.25)
                return d <= 0.22
            prev_d = min(prev_d, d)
            ang_err = normalize_angle(math.atan2(dy, dx) - rp[2])
            vx = max(0.06, min(0.12, 0.5 * d))
            wz = max(-0.15, min(0.15, 0.8 * ang_err))
            self._publish_velocity(vx, wz)
            time.sleep(0.05)

        self.stop_robot(settle_sec=0.25)
        rp_end = self.get_robot_pose_map(timeout_sec=0.5)
        return rp_end is not None and math.hypot(tx - rp_end[0], ty - rp_end[1]) <= 0.22

    def execute_follow_path(
        self,
        path_msg: Path,
        label_desc: str,
        publish_global: bool = True,
        target_xy=None,
        seg_dir=None,
    ) -> bool:
        """
        Kirim Global Path segmen ke `/follow_path` (`DWBLocalPlanner` untuk Local Path)
        sambil memantau jarak aktual TF 20 Hz ke `target_xy` agar memotong tepat di titik
        sudut/station tanpa terjebak deadzone `0.20m..0.25m` milik RotateToGoalCritic.
        """
        if not self.follow_path_client.wait_for_server(timeout_sec=4.0):
            print('[!] Action server `/follow_path` tidak tersedia!')
            return False

        if publish_global:
            self.global_path_pub.publish(path_msg)

        goal = FollowPath.Goal()
        goal.path = path_msg
        goal.controller_id = ''
        goal.goal_checker_id = ''

        done_evt = threading.Event()
        holder = {'status': None, 'gh': None, 'speed': 0.25, 'fb_dist': float('inf')}
        last_print = [0.0]

        def _fb_cb(fb_msg):
            fb = fb_msg.feedback
            holder['speed'] = float(fb.speed)
            holder['fb_dist'] = float(fb.distance_to_goal)
            now_t = time.time()
            if now_t - last_print[0] >= 2.0:
                last_print[0] = now_t
                shown_dist = holder['fb_dist']
                if target_xy is not None:
                    rp_now = self.get_robot_pose_map(timeout_sec=0.1)
                    if rp_now is not None:
                        shown_dist = math.hypot(target_xy[0] - rp_now[0], target_xy[1] - rp_now[1])
                print(
                    f'  -> [{label_desc}] Sisa jarak: {shown_dist:.2f} m | '
                    f'Kecepatan: {fb.speed:.2f} m/s'
                )

        def _goal_resp_cb(fut):
            gh = fut.result()
            if not gh or not gh.accepted:
                print('[!] Goal FollowPath ditolak oleh controller_server.')
                done_evt.set()
                return
            holder['gh'] = gh
            gh.get_result_async().add_done_callback(_res_cb)

        def _res_cb(fut):
            holder['status'] = fut.result().status
            done_evt.set()

        send_fut = self.follow_path_client.send_goal_async(goal, feedback_callback=_fb_cb)
        send_fut.add_done_callback(_goal_resp_cb)

        print(f'[▶] AMR bergerak menjalankan {label_desc} (Local Obstacle Avoidance aktif)...')
        stall_since = None
        started_t = time.time()

        while not done_evt.wait(timeout=0.05):
            if not rclpy.ok():
                return False
            if target_xy is None:
                continue

            rp = self.get_robot_pose_map(timeout_sec=0.1)
            if rp is None:
                continue

            tx, ty = target_xy
            d_rem = math.hypot(tx - rp[0], ty - rp[1])
            s_past = -1.0
            if seg_dir is not None:
                s_past = (rp[0] - tx) * seg_dir[0] + (rp[1] - ty) * seg_dir[1]

            # 1) Potong tepat saat robot mencapai titik sudut/station sebenarnya (<= 0.15m atau lewat garis)
            if d_rem <= 0.15 or (s_past >= -0.03 and d_rem <= 0.25):
                if holder['gh'] is not None:
                    holder['gh'].cancel_goal_async()
                done_evt.wait(timeout=1.0)
                self.stop_robot(settle_sec=0.30)
                return True

            # 2) Bila target dekat dinding (tanpa ruang ekstensi) dan DWB berhenti di deadzone <= 0.30m
            if (time.time() - started_t) > 2.0 and d_rem <= 0.32 and abs(holder['speed']) < 0.025:
                if stall_since is None:
                    stall_since = time.time()
                elif (time.time() - stall_since) >= 1.5:
                    if holder['gh'] is not None:
                        holder['gh'].cancel_goal_async()
                    done_evt.wait(timeout=1.0)
                    self.stop_robot(settle_sec=0.25)
                    return self._creep_to_point(tx, ty)
            else:
                stall_since = None

        if holder['status'] == GoalStatus.STATUS_SUCCEEDED:
            return True

        # Cek apakah sebenarnya sudah tiba dalam radius toleransi
        if target_xy is not None:
            rp_end = self.get_robot_pose_map(timeout_sec=0.4)
            if rp_end is not None and math.hypot(target_xy[0] - rp_end[0], target_xy[1] - rp_end[1]) <= 0.22:
                return True
        return False

    def execute_segmented_route(self, route_res, label_desc: str) -> bool:
        """
        Pecah rute menjadi segmen-segmen lurus di setiap belokan 90°:
        Di tiap segmen -> Stop -> Rotate in-place ke heading jalur -> FollowPath lurus.
        Dilengkapi retry + clear_local_costmap otomatis agar 100% andal.
        """
        full_global_path = self.build_oriented_global_path(route_res.path, prepend_robot_pose=True)
        self.global_path_pub.publish(full_global_path)

        corners = extract_route_corners(route_res, angle_thresh_rad=0.25)
        rpose = self.get_robot_pose_map(timeout_sec=0.8)
        if rpose is not None:
            corners = trim_corners_from_robot_pose(corners, rpose[0], rpose[1], arrival_tol=0.20)

        if len(corners) < 2:
            return True

        n_segs = len(corners) - 1
        print(f'[i] Rute dipecah menjadi {n_segs} segmen lurus (Stop & Rotate pada setiap belokan).')

        with self._lock:
            map_msg = self.latest_map_msg

        for seg_idx in range(n_segs):
            ax, ay, _ = corners[seg_idx]
            bx, by, _ = corners[seg_idx + 1]
            seg_dx, seg_dy = bx - ax, by - ay
            seg_len = math.hypot(seg_dx, seg_dy)
            if seg_len < 0.05:
                continue
            ux, uy = seg_dx / seg_len, seg_dy / seg_len
            safe_ext = compute_safe_extension_dist(
                map_msg, bx, by, ux, uy, max_ext=0.32, safety_radius_m=0.50
            )

            seg_ok = False
            for attempt in range(2):
                live_pose = self.get_robot_pose_map(timeout_sec=0.8)
                robot_xy = (live_pose[0], live_pose[1]) if live_pose is not None else None
                if robot_xy is not None and math.hypot(bx - robot_xy[0], by - robot_xy[1]) <= 0.18:
                    seg_ok = True
                    break

                dense_tuples, init_yaw = build_densified_segment_points(
                    ax, ay, bx, by,
                    robot_xy=robot_xy,
                    density=0.10,
                    extend_dist=safe_ext,
                )
                if not dense_tuples:
                    seg_ok = True
                    break

                seg_label = f'{label_desc} [Segmen {seg_idx + 1}/{n_segs}]'
                if attempt > 0:
                    print(f'  [↻ Retry] Mengulangi sisa {seg_label} setelah clear local costmap...')
                    self.clear_local_costmap()

                self.rotate_in_place_to_heading(init_yaw, seg_label)

                # Bangun ulang titik segmen sesudah rotasi agar posisi awal 100% presisi
                post_rot = self.get_robot_pose_map(timeout_sec=0.5)
                post_xy = (post_rot[0], post_rot[1]) if post_rot is not None else robot_xy
                dense_tuples, _ = build_densified_segment_points(
                    ax, ay, bx, by,
                    robot_xy=post_xy,
                    density=0.10,
                    extend_dist=safe_ext,
                )
                if not dense_tuples:
                    seg_ok = True
                    break

                seg_path = self._dense_tuples_to_path_msg(dense_tuples)
                seg_ok = self.execute_follow_path(
                    seg_path,
                    seg_label,
                    publish_global=False,
                    target_xy=(bx, by),
                    seg_dir=(ux, uy),
                )
                self.stop_robot(settle_sec=0.30)
                if seg_ok:
                    break

            if not seg_ok:
                return False

        return True

    def find_closest_locked_node_id(self, x: float, y: float):
        """Cari node ID terdekat pada locked GeoJSON aktif dari posisi (x, y)."""
        if not self.locked_geojson_data:
            return None, float('inf')
        best_id = None
        best_d = float('inf')
        for feat in self.locked_geojson_data.get('features', []):
            if feat.get('geometry', {}).get('type') == 'Point':
                nid = int(feat['properties']['id'])
                coords = feat['geometry']['coordinates']
                d = math.hypot(float(coords[0]) - x, float(coords[1]) - y)
                if d < best_d:
                    best_d = d
                    best_id = nid
        return best_id, best_d

    # ==================================================================
    # FASE 1 & 2: GENERATE GRAPH KAKU -> PILIH STATION -> PILIH 1 DARI K JALUR
    # ==================================================================

    def wait_and_build_base_graph(self) -> bool:
        print('\n[*] Menunggu data peta dari `/map` (Gazebo / SLAM)...')
        got_map = self.map_received_event.wait(timeout=6.0)

        if got_map and self.latest_map_msg is not None:
            with self._lock:
                msg = self.latest_map_msg
            free_raw, occ_mask, res, ox, oy = occupancy_grid_msg_to_arrays(msg)
            src_info = f'topik live /map ({msg.info.width}x{msg.info.height}, res={res:.3f}m)'
        elif self.map_yaml_fallback and os.path.exists(self.map_yaml_fallback):
            free_raw, occ_mask, res, ox, oy = load_yaml_map_to_arrays(self.map_yaml_fallback)
            src_info = f'file fallback {self.map_yaml_fallback}'
        else:
            print('[!] Belum menerima pesan di `/map`. Pastikan Gazebo / map_server / slam_toolbox sudah berjalan.')
            return False

        print(f'[✓] Peta diterima dari {src_info}.')
        raw_sp = input(
            f'Kerapatan grid lurus dalam meter [Enter = default {self.grid_spacing:.2f}m]: '
        ).strip()
        if raw_sp:
            try:
                self.grid_spacing = max(0.7, float(raw_sp))
            except ValueError:
                pass

        graph = generate_orthogonal_graph(
            free_raw,
            occ_mask,
            res,
            ox,
            oy,
            grid_spacing=self.grid_spacing,
            min_clearance=self.min_clearance,
        )
        if len(graph['nodes']) < 2:
            print('[!] Area bebas pada peta terlalu sempit untuk membentuk graph.')
            return False

        with self._lock:
            self.base_graph = graph
            self.stations = []
            self.selected_routes = []
            self.candidate_routes = []
            self.viz_mode = 'base_select'

        self.publish_visualization()
        print(
            f'[✓] Auto-Generated Orthogonal Graph selesai! '
            f'Nodes: {len(graph["nodes"])} | Edges lurus: {len(graph["edges"])} | '
            f'Clearance aman: {graph["effective_clearance"]:.2f}m'
        )
        print('    -> Graph sudah tampil di RViz pada topik `/follow_route/markers`.')
        return True

    def interactive_select_stations(self) -> bool:
        print('\n======================================================')
        print('   TAHAP 1: PILIH TEMPAT PERHENTIAN (STATIONS)')
        print('======================================================')
        print('Cara memilih titik perhentian (minimal 2 Station):')
        print('  • Di RViz     : Klik toolbar "Publish Point" lalu klik dekat node di peta')
        print('  • Di Terminal : Ketik `<node_id>` atau `<node_id> <NamaStation>` (contoh: `12 Gudang_A`)')
        print('  • Perintah    : [l] lihat daftar station | [u] hapus terakhir | [g] generate ulang graph | [d] selesai')

        self.accept_rviz_station_clicks = True
        try:
            while rclpy.ok():
                raw = input(
                    '\nPilih Station (klik RViz / ketik ID node), [u]=undo, [l]=list, [d]=selesai: '
                ).strip()
                if not raw:
                    continue
                cmd = raw.lower()

                if cmd == 'd':
                    with self._lock:
                        n_st = len(self.stations)
                    if n_st < 2:
                        print('[!] Pilih minimal 2 Station terlebih dahulu.')
                        continue
                    break

                if cmd == 'l':
                    self._print_stations_table()
                    continue

                if cmd == 'u':
                    with self._lock:
                        if self.stations:
                            removed = self.stations.pop()
                            print(f'[-] Station [S{removed["station_id"]}] {removed["name"]} dihapus.')
                        else:
                            print('[i] Daftar Station masih kosong.')
                    self.publish_visualization()
                    continue

                if cmd == 'g':
                    self.accept_rviz_station_clicks = False
                    self.wait_and_build_base_graph()
                    self.accept_rviz_station_clicks = True
                    continue

                parts = raw.split(maxsplit=1)
                try:
                    nid = int(parts[0])
                except ValueError:
                    print('[!] Perintah tidak dikenal. Ketik angka Node ID, atau [l/u/g/d].')
                    continue

                with self._lock:
                    nodes = self.base_graph['nodes']
                    if nid not in nodes:
                        print(f'[!] Node {nid} tidak ditemukan (rentang 0..{len(nodes) - 1}).')
                        continue
                    dup = [s for s in self.stations if s['base_node_id'] == nid]
                    if dup:
                        print(f'[i] Node {nid} sudah terdaftar sebagai [S{dup[0]["station_id"]}] {dup[0]["name"]}.')
                        continue
                    sid = len(self.stations)
                    default_lbl = chr(ord('A') + sid) if sid < 26 else str(sid)
                    name = parts[1].strip().replace(' ', '_') if len(parts) > 1 else f'Station_{default_lbl}'
                    st_entry = {
                        'station_id': sid,
                        'name': name,
                        'base_node_id': nid,
                        'x': nodes[nid]['x'],
                        'y': nodes[nid]['y'],
                    }
                    self.stations.append(st_entry)

                self.publish_visualization()
                print(
                    f'[✓] Ditambahkan [S{st_entry["station_id"]}] {st_entry["name"]} '
                    f'di Node {nid} ({st_entry["x"]:.2f}, {st_entry["y"]:.2f})'
                )
        finally:
            self.accept_rviz_station_clicks = False

        self._print_stations_table()
        return True

    def _print_stations_table(self):
        with self._lock:
            sts = list(self.stations)
        print('\n--- Daftar Station Terpilih ---')
        if not sts:
            print('  (Belum ada station)')
            return
        for s in sts:
            print(
                f'  [S{s["station_id"]}] {s["name"]:<14} | Base Node {s["base_node_id"]:<3} | '
                f'({s["x"]:.2f}, {s["y"]:.2f})'
            )

    def interactive_select_routes_between_stations(self) -> bool:
        print('\n======================================================')
        print('   TAHAP 2: PILIH 1 JALUR RESMI ANTAR STATION')
        print('======================================================')
        self._print_stations_table()

        with self._lock:
            n_st = len(self.stations)

        while rclpy.ok():
            # Jika hanya ada 2 station dan belum ada rute, langsung pilih untuk S0 <-> S1
            if n_st == 2 and not self.selected_routes:
                s_from, s_to = 0, 1
            else:
                print('\nTentukan pasangan Station yang ingin dihubungkan:')
                self._print_stations_table()
                if self.selected_routes:
                    print('Rute yang sudah dikunci sejauh ini:')
                    for idx, rt in enumerate(self.selected_routes, start=1):
                        arrow = '<->' if rt['bidirectional'] else '-->'
                        print(f'  {idx}. S{rt["from_station"]} {arrow} S{rt["to_station"]}')
                pair_raw = input(
                    'Ketik `<asal> <tujuan>` (contoh: `0 1`), atau [d] selesai simpan graph: '
                ).strip().lower()
                if pair_raw == 'd':
                    if not self.selected_routes:
                        print('[!] Pilih minimal 1 jalur antar-station sebelum menyimpan.')
                        continue
                    break
                tokens = [t.lstrip('s') for t in pair_raw.replace(',', ' ').split()]
                if len(tokens) < 2 or not (tokens[0].isdigit() and tokens[1].isdigit()):
                    print('[!] Format input: dua nomor station, misal `0 1`, atau `d` jika selesai.')
                    continue
                s_from, s_to = int(tokens[0]), int(tokens[1])
                if s_from == s_to or not (0 <= s_from < n_st and 0 <= s_to < n_st):
                    print('[!] Nomor station tidak valid atau sama.')
                    continue

            st_a = self.stations[s_from]
            st_b = self.stations[s_to]
            candidates = find_k_orthogonal_routes(
                self.base_graph['nodes'],
                self.base_graph['adj'],
                st_a['base_node_id'],
                st_b['base_node_id'],
                k=self.max_alternatives,
            )

            if not candidates:
                print(
                    f'[!] Tidak ditemukan jalur terhubung pada graph antara '
                    f'[S{s_from}] {st_a["name"]} dan [S{s_to}] {st_b["name"]}.'
                )
                if n_st == 2:
                    return False
                continue

            with self._lock:
                self.candidate_routes = candidates
                self.viz_mode = 'candidate_preview'
            self.publish_visualization()

            print(
                f'\nDitemukan {len(candidates)} alternatif jalur kaku dari '
                f'[S{s_from}] {st_a["name"]} ke [S{s_to}] {st_b["name"]} (sudah ditampilkan berwarna di RViz):'
            )
            for cand in candidates:
                _, _, _, cname = CANDIDATE_COLORS[(cand['rank'] - 1) % len(CANDIDATE_COLORS)]
                print(
                    f'  [{cand["rank"]}] Warna {cname:<7} | Jarak = {cand["distance_m"]:6.2f} m | '
                    f'Belokan 90° = {cand["num_turns"]}x'
                )

            picked_idx = 0
            if len(candidates) == 1:
                print('Hanya ada 1 jalur yang memungkinkan, otomatis memilih Jalur [1].')
            else:
                while rclpy.ok():
                    pick_raw = input(f'Pilih 1 jalur resmi [1..{len(candidates)}] (default=1): ').strip()
                    if not pick_raw:
                        picked_idx = 0
                        break
                    if pick_raw.isdigit() and 1 <= int(pick_raw) <= len(candidates):
                        picked_idx = int(pick_raw) - 1
                        break
                    print(f'Masukkan angka 1 sampai {len(candidates)}.')

            bidir_raw = input('Jadikan jalur 2 arah (pulang-pergi)? [Y/n]: ').strip().lower()
            is_bidir = bidir_raw != 'n'

            chosen = candidates[picked_idx]
            # Timpa bila pasangan yang sama sudah pernah dipilih sebelumnya
            self.selected_routes = [
                r for r in self.selected_routes
                if not (r['from_station'] == s_from and r['to_station'] == s_to)
            ]
            self.selected_routes.append({
                'from_station': s_from,
                'to_station': s_to,
                'bidirectional': is_bidir,
                'node_ids': chosen['node_ids'],
            })
            print(
                f'[✓] Jalur [{chosen["rank"]}] dikunci untuk S{s_from} '
                f'{"<->" if is_bidir else "-->"} S{s_to} ({chosen["distance_m"]:.2f} m).'
            )

            if n_st == 2:
                more = input('Ingin mengatur ulang jalur pasangan ini? [y/N]: ').strip().lower()
                if more != 'y':
                    break
                self.selected_routes.clear()

        # Simpan ke GeoJSON dan aktifkan ke route_server
        meta = export_locked_geojson(
            self.base_graph['nodes'],
            self.stations,
            self.selected_routes,
            self.locked_geojson_path,
            self.locked_meta_path,
        )
        with open(self.locked_geojson_path, 'r', encoding='utf-8') as f:
            geo_data = json.load(f)

        with self._lock:
            self.locked_meta = meta
            self.locked_geojson_data = geo_data
            self.candidate_routes = []
            self.viz_mode = 'locked_operational'

        self.publish_visualization()
        loaded_ok = self.reload_route_server_graph(self.locked_geojson_path)
        print('\n======================================================')
        print('[✓] GRAPH RUTE RESMI TERSIMPAN & AKTIF!')
        print(f'  • File GeoJSON : {self.locked_geojson_path}')
        print(f'  • Nodes Aktif  : {meta["num_geojson_nodes"]} | Directed Edges: {meta["num_geojson_edges"]}')
        print(
            f'  • Route Server : '
            f'{"Berhasil live-reload (/set_route_graph)" if loaded_ok else " Tersimpan di disk (menunggu route_server aktif)"}'
        )
        print('======================================================')
        return True

    def load_saved_locked_graph(self) -> bool:
        if not (os.path.exists(self.locked_geojson_path) and os.path.exists(self.locked_meta_path)):
            return False
        with open(self.locked_meta_path, 'r', encoding='utf-8') as f:
            meta = json.load(f)
        with open(self.locked_geojson_path, 'r', encoding='utf-8') as f:
            geo_data = json.load(f)

        with self._lock:
            self.locked_meta = meta
            self.locked_geojson_data = geo_data
            self.viz_mode = 'locked_operational'

        self.publish_visualization()
        loaded_ok = self.reload_route_server_graph(self.locked_geojson_path)
        print(
            f'[✓] Memuat graph & {len(meta.get("stations", []))} Station tersimpan '
            f'({"live-loaded ke route_server" if loaded_ok else "route_server belum merespons"}).'
        )
        return True

    # ==================================================================
    # FASE 3: LOOP OPERASI PERINTAH JALAN ANTAR-STATION
    # ==================================================================

    def _resolve_station_input(self, text: str):
        if not self.locked_meta:
            return None
        stations = self.locked_meta.get('stations', [])
        clean = text.strip()
        if not clean:
            return None
        # Cek format S0 / 0
        num_cand = clean.lstrip('sS')
        if num_cand.isdigit():
            sid = int(num_cand)
            for st in stations:
                if int(st['station_id']) == sid:
                    return st
        # Cek nama station case-insensitive
        for st in stations:
            if st['name'].lower() == clean.lower():
                return st
        return None

    def navigate_station_command(self, goal_st: dict, start_st: dict = None) -> bool:
        """Eksekusi navigasi ke `goal_st` (opsional lewat `start_st`) dengan presisi penuh."""
        self.reload_route_server_graph(self.locked_geojson_path)

        rpose = self.get_robot_pose_map(timeout_sec=1.0)
        auto_start_gid = None
        if rpose is not None:
            auto_start_gid, _ = self.find_closest_locked_node_id(rpose[0], rpose[1])

        if start_st is not None:
            if rpose is not None:
                dist_to_start = math.hypot(rpose[0] - start_st['x'], rpose[1] - start_st['y'])
                if (
                    dist_to_start > 0.45
                    and auto_start_gid is not None
                    and auto_start_gid != start_st['geojson_node_id']
                ):
                    print(
                        f'[i] AMR berjarak {dist_to_start:.2f}m dari titik asal [S{start_st["station_id"]}] '
                        f'{start_st["name"]}. Menuju titik asal terlebih dahulu lewat graph...'
                    )
                    pre_res = self.compute_graph_route(auto_start_gid, start_st['geojson_node_id'])
                    if pre_res is not None and len(pre_res.path.poses) > 1:
                        ok_pre = self.execute_segmented_route(
                            pre_res, f'Menuju Titik Asal [S{start_st["station_id"]}] {start_st["name"]}'
                        )
                        if not ok_pre:
                            print('[!] Gagal mencapai titik asal.')
                            return False
            start_gid = int(start_st['geojson_node_id'])
        else:
            if auto_start_gid is None:
                print('[!] Tidak dapat mendeteksi posisi awal dari TF. Ketik `<Asal> <Tujuan>` atau `pose`.')
                return False
            start_gid = int(auto_start_gid)

        goal_gid = int(goal_st['geojson_node_id'])
        if start_gid == goal_gid:
            rpose = self.get_robot_pose_map(timeout_sec=0.6)
            gx, gy = float(goal_st['x']), float(goal_st['y'])
            if rpose is not None and math.hypot(rpose[0] - gx, rpose[1] - gy) > 0.22:
                dx, dy = gx - rpose[0], gy - rpose[1]
                d_len = math.hypot(dx, dy)
                ux, uy = dx / d_len, dy / d_len
                with self._lock:
                    map_msg = self.latest_map_msg
                safe_ext = compute_safe_extension_dist(map_msg, gx, gy, ux, uy, max_ext=0.32, safety_radius_m=0.50)
                dense_t, init_yaw = build_densified_segment_points(
                    rpose[0], rpose[1], gx, gy,
                    robot_xy=(rpose[0], rpose[1]), density=0.10, extend_dist=safe_ext,
                )
                if dense_t:
                    self.rotate_in_place_to_heading(init_yaw, f'Merapat ke [S{goal_st["station_id"]}]')
                    ok_dock = self.execute_follow_path(
                        self._dense_tuples_to_path_msg(dense_t),
                        f'Merapat ke [S{goal_st["station_id"]}] {goal_st["name"]}',
                        target_xy=(gx, gy),
                        seg_dir=(ux, uy),
                    )
                    self.stop_robot()
                    return ok_dock
            print(f'[✓] AMR sudah berada di tujuan [S{goal_st["station_id"]}] {goal_st["name"]}.')
            return True

        route_res = self.compute_graph_route(start_gid, goal_gid)
        if route_res is None or len(route_res.path.poses) < 2:
            print(
                f'[!] Tidak ada rute terkunci dari Node {start_gid} ke [S{goal_st["station_id"]}] {goal_st["name"]}. '
                f'Gunakan perintah `setup` bila ingin menambah jalur tersebut.'
            )
            return False

        label = (
            f'[S{start_st["station_id"]}] {start_st["name"]} -> [S{goal_st["station_id"]}] {goal_st["name"]}'
            if start_st else f'Posisi Sekarang -> [S{goal_st["station_id"]}] {goal_st["name"]}'
        )
        ok = self.execute_segmented_route(route_res, label)
        if ok:
            print(f'[✓] BERHASIL TIBA di [S{goal_st["station_id"]}] {goal_st["name"]}!')
        else:
            print(f'[!] Navigasi menuju [S{goal_st["station_id"]}] {goal_st["name"]} terhenti / gagal.')
        return ok

    def operational_navigation_loop(self):
        while rclpy.ok():
            stations = self.locked_meta.get('stations', []) if self.locked_meta else []
            print('\n======================================================')
            print('   MODE OPERASI FOLLOW_ROUTE (GLOBAL GRAPH + LOCAL DWB)')
            print('======================================================')
            for st in stations:
                print(
                    f'  [S{st["station_id"]}] {st["name"]:<14} '
                    f'(Node GeoJSON={st["geojson_node_id"]}, x={st["x"]:.2f}, y={st["y"]:.2f})'
                )

            rpose = self.get_robot_pose_map(timeout_sec=0.8)
            nearest_st_desc = 'belum terbaca'
            if rpose is not None:
                rx, ry, ryaw = rpose
                best_st = min(
                    stations,
                    key=lambda s: math.hypot(s['x'] - rx, s['y'] - ry),
                    default=None,
                )
                if best_st is not None:
                    d_st = math.hypot(best_st['x'] - rx, best_st['y'] - ry)
                    nearest_st_desc = f'[S{best_st["station_id"]}] {best_st["name"]} (jarak {d_st:.2f}m)'
                print(
                    f'\nPosisi AMR sekarang : ({rx:.2f}, {ry:.2f}, {math.degrees(ryaw):.0f}°) '
                    f'| Dekat: {nearest_st_desc}'
                )
            else:
                print('\n[!] Posisi TF AMR belum terbaca.')

            print('\nPerintah: ketik Tujuan (misal `S1` atau `1`), atau `<Asal> <Tujuan>` (misal `S0 S1`),')
            print('          [setup] buat/pilih ulang graph & station | [pose] update posisi awal | [q] keluar')
            cmd = input('Gerakkan AMR >> ').strip()
            if not cmd:
                continue
            low = cmd.lower()
            if low == 'q':
                return 'quit'
            if low == 'setup':
                return 'setup'
            if low == 'pose':
                if os.path.exists(SESSION_STATE_FILE):
                    os.remove(SESSION_STATE_FILE)
                self.ensure_initial_pose_once()
                continue

            tokens = cmd.replace('->', ' ').replace(',', ' ').split()
            if len(tokens) == 1:
                start_st = None
                goal_st = self._resolve_station_input(tokens[0])
            else:
                start_st = self._resolve_station_input(tokens[0])
                goal_st = self._resolve_station_input(tokens[1])

            if goal_st is None:
                print('[!] Station tujuan tidak dikenali. Gunakan nomor seperti `0`, `S1`, atau nama Station.')
                continue

            self.navigate_station_command(goal_st, start_st)

        return 'quit'

    # ==================================================================
    # MAIN CLI LOOP
    # ==================================================================

    def cli_main_loop(self):
        time.sleep(0.6)
        try:
            print('\n======================================================')
            print('        AMR FOLLOW_ROUTE ENVIRONMENT (NAV2)')
            print('======================================================')

            has_saved = os.path.exists(self.locked_geojson_path) and os.path.exists(self.locked_meta_path)
            need_setup = True

            if has_saved:
                print('Ditemukan konfigurasi Graph & Station yang pernah disimpan:')
                print(f'  -> {self.locked_geojson_path}')
                print('  [1] Generate Graph Kaku Baru dari `/map` (Gazebo / SLAM)')
                print('  [2] Langsung Pakai Graph & Station Tersimpan')
                ans = input('Pilih mode [1/2, default=1]: ').strip()
                if ans == '2':
                    if self.load_saved_locked_graph():
                        need_setup = False

            # Definisi posisi awal (cukup 1x selama seluruh stack Gazebo/Nav2 belum di-close)
            self.ensure_initial_pose_once()

            while rclpy.ok():
                if need_setup:
                    if not self.wait_and_build_base_graph():
                        retry = input('Coba baca `/map` lagi? [Y/n]: ').strip().lower()
                        if retry == 'n':
                            break
                        continue
                    if not self.interactive_select_stations():
                        continue
                    if not self.interactive_select_routes_between_stations():
                        continue
                    need_setup = False

                next_action = self.operational_navigation_loop()
                if next_action == 'setup':
                    need_setup = True
                    continue
                break

        except (EOFError, KeyboardInterrupt):
            pass
        finally:
            print('\nMenutup node follow_route_env (Gazebo & Nav2 tetap berjalan)...')
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    use_sim = detect_sim_time_active(timeout_sec=2.5)
    node = FollowRouteEnvironment(use_sim_time_override=use_sim)
    node.get_logger().info(f'follow_route_env aktif dengan use_sim_time={use_sim}')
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
