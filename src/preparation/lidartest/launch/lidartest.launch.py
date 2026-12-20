"""
lidartest.launch.py

Launches the dual-LiDAR hardware test & RViz2 visualization stack:
  1. robot_state_publisher & joint_state_publisher (AMR URDF)
  2. ydlidar_ros2_driver_node for Front (/front_scan) & Rear (/rear_scan)
  3. simple_scan_merger (/front_scan + /rear_scan -> /scan)
  4. scan_display_mux_node (routes front | rear | merge -> /lidartest/display_scan for RViz2)
  5. obstacle_reporter_node (logs Lidar depan/belakang connect & publishes /lidartest/obstacles)
  6. rviz2 (preconfigured with URDF RobotModel, TF, /lidartest/display_scan, and nearest marker)
"""

import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _resolve_cp210x_port(preferred_port: str, target_serial: str) -> str:
    """Return preferred_port if present; otherwise match CP210x USB serial in sysfs."""
    if os.path.exists(preferred_port):
        return preferred_port

    for tty_path in sorted(glob.glob('/sys/class/tty/ttyUSB*')):
        cur = os.path.realpath(os.path.join(tty_path, 'device'))
        for _ in range(5):
            vendor_file = os.path.join(cur, 'idVendor')
            product_file = os.path.join(cur, 'idProduct')
            serial_file = os.path.join(cur, 'serial')
            if os.path.exists(vendor_file) and os.path.exists(product_file):
                try:
                    with open(vendor_file, 'r', encoding='utf-8') as f:
                        vendor = f.read().strip()
                    with open(product_file, 'r', encoding='utf-8') as f:
                        product = f.read().strip()
                    serial = ''
                    if os.path.exists(serial_file):
                        with open(serial_file, 'r', encoding='utf-8') as f:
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

    return preferred_port


def _launch_setup(context, *args, **kwargs):  # noqa: ARG001
    pkg_lidartest = get_package_share_directory('lidartest')
    pkg_desc = get_package_share_directory('amr_description')

    urdf_xacro = os.path.join(pkg_desc, 'urdf', 'amr.urdf.xacro')
    front_lidar_yaml = os.path.join(pkg_lidartest, 'config', 'front_lidar.yaml')
    rear_lidar_yaml = os.path.join(pkg_lidartest, 'config', 'rear_lidar.yaml')
    merger_yaml = os.path.join(pkg_lidartest, 'config', 'simple_scan_merger.yaml')
    rviz_config = os.path.join(pkg_lidartest, 'rviz', 'lidartest.rviz')

    req_front = LaunchConfiguration('front_lidar_port').perform(context)
    req_rear = LaunchConfiguration('rear_lidar_port').perform(context)
    front_port = _resolve_cp210x_port(req_front, '0001')
    rear_port = _resolve_cp210x_port(req_rear, '0002')

    use_rviz = LaunchConfiguration('use_rviz')
    use_hardware = LaunchConfiguration('use_hardware')
    mode = LaunchConfiguration('mode')

    robot_desc = ParameterValue(Command(['xacro ', urdf_xacro]), value_type=str)

    front_status = 'TERDETEKSI' if os.path.exists(front_port) else 'TIDAK DITEMUKAN'
    rear_status = 'TERDETEKSI' if os.path.exists(rear_port) else 'TIDAK DITEMUKAN'

    return [
        LogInfo(msg=f'[lidartest] Port LiDAR depan   : {front_port} ({front_status})'),
        LogInfo(msg=f'[lidartest] Port LiDAR belakang: {rear_port} ({rear_status})'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': False}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': False}],
            output='screen',
        ),
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='lidar_front',
            namespace='/',
            parameters=[front_lidar_yaml, {'port': front_port, 'use_sim_time': False}],
            remappings=[('/scan', '/front_scan')],
            output='screen',
            emulate_tty=True,
            respawn=True,
            respawn_delay=3.0,
            condition=IfCondition(use_hardware),
        ),
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='lidar_rear',
            namespace='/',
            parameters=[rear_lidar_yaml, {'port': rear_port, 'use_sim_time': False}],
            remappings=[('/scan', '/rear_scan')],
            output='screen',
            emulate_tty=True,
            respawn=True,
            respawn_delay=3.0,
            condition=IfCondition(use_hardware),
        ),
        Node(
            package='ros2_laser_scan_merger',
            executable='simple_scan_merger',
            name='simple_scan_merger',
            parameters=[merger_yaml, {'use_sim_time': False}],
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='lidartest',
            executable='scan_display_mux_node.py',
            name='scan_display_mux_node',
            parameters=[{'display_mode': mode, 'use_sim_time': False}],
            output='screen',
        ),
        Node(
            package='lidartest',
            executable='obstacle_reporter_node.py',
            name='obstacle_reporter_node',
            parameters=[{'display_mode': mode, 'use_sim_time': False}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': False}],
            output='screen',
            condition=IfCondition(use_rviz),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'front_lidar_port',
            default_value='/dev/amr_lidar_front',
            description='Serial port for front YDLIDAR',
        ),
        DeclareLaunchArgument(
            'rear_lidar_port',
            default_value='/dev/amr_lidar_rear',
            description='Serial port for rear YDLIDAR',
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='merge',
            description='Initial RViz scan display mode: front | rear | merge',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 visualization if true',
        ),
        DeclareLaunchArgument(
            'use_hardware',
            default_value='true',
            description='Launch physical ydlidar_ros2_driver nodes if true',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
