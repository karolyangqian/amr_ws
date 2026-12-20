#!/usr/bin/env python3
"""
follow_route.py
===============
• Tanpa argumen (`python3 scripts/follow_route.py`):
    Menjalankan environment interaktif `follow_route_env` (Auto-Generate Graph Kaku,
    Pilih Station, Pilih 1 dari K Jalur, dan Navigasi Berulang dengan Stop-Rotate per 90°).
• Dengan argumen (`python3 scripts/follow_route.py <goal_id> [start_id]`):
    Mode eksekusi langsung satu tujuan menggunakan engine `FollowRouteEnvironment`
    yang sama (kompatibel dengan `/trigger_route` service).
"""

import json
import math
import os
import sys
import threading
import time

import rclpy

ws_mod_dir = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        '..', 'src', 'subsystems', 'amr_navigation', 'amr_navigation',
    )
)
if os.path.isdir(ws_mod_dir) and ws_mod_dir not in sys.path:
    sys.path.insert(0, ws_mod_dir)

try:
    from amr_navigation.follow_route_env import (
        FollowRouteEnvironment,
        detect_sim_time_active,
        main as env_main,
    )
except ImportError:
    from follow_route_env import (  # type: ignore
        FollowRouteEnvironment,
        detect_sim_time_active,
        main as env_main,
    )


def _run_direct_goal(node: FollowRouteEnvironment, goal_id: int, start_id, exit_code_holder: list):
    try:
        time.sleep(1.0)
        node.load_saved_locked_graph()
        if start_id is None:
            rpose = node.get_robot_pose_map(timeout_sec=2.0)
            if rpose is not None and node.locked_geojson_data:
                start_id, _ = node.find_closest_locked_node_id(rpose[0], rpose[1])
        if start_id is None:
            start_id = 0

        if int(start_id) == int(goal_id):
            node.get_logger().info(f'Robot sudah berada di Node tujuan ({goal_id}).')
            exit_code_holder[0] = 0
            return

        route_res = node.compute_graph_route(int(start_id), int(goal_id))
        if route_res is None or len(route_res.path.poses) < 2:
            node.get_logger().error(f'Gagal menghitung rute Node {start_id} -> Node {goal_id}.')
            exit_code_holder[0] = 1
            return

        ok = node.execute_segmented_route(route_res, f'Node {start_id} -> Node {goal_id}')
        exit_code_holder[0] = 0 if ok else 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def main():
    if len(sys.argv) <= 1:
        env_main()
        return

    goal_id = int(sys.argv[1])
    start_id = int(sys.argv[2]) if len(sys.argv) > 2 else None

    rclpy.init()
    use_sim = detect_sim_time_active(timeout_sec=2.5)
    node = FollowRouteEnvironment(use_sim_time_override=use_sim, start_cli=False)
    exit_code = [1]
    worker = threading.Thread(
        target=_run_direct_goal,
        args=(node, goal_id, start_id, exit_code),
        daemon=True,
    )
    worker.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code[0])


if __name__ == '__main__':
    main()
