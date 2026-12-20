#!/usr/bin/env python3
"""
graph_generator.py
==================
Generator graph ortogonal kaku (90° lurus horizontal/vertikal) otomatis
dari OccupancyGrid (/map Gazebo maupun live SLAM) serta pencarian K alternatif
jalur lurus (Yen's K-Shortest Loopless Paths dengan penalti belokan) dan
ekspor ke format GeoJSON standar nav2_route.
"""

from collections import deque
import heapq
import json
import math
import os

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt, label as nd_label
import yaml


# ======================================================================
# 1. KONVERSI OCCUPANCY GRID / MAP FILE KE MASK FREE & OCCUPIED
# ======================================================================

def occupancy_grid_msg_to_arrays(msg):
    """Konversi nav_msgs/msg/OccupancyGrid ke (free_mask, occ_mask, res, ox, oy)."""
    w = int(msg.info.width)
    h = int(msg.info.height)
    res = float(msg.info.resolution)
    ox = float(msg.info.origin.position.x)
    oy = float(msg.info.origin.position.y)

    data = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
    occ_mask = data >= 50
    free_raw = (data >= 0) & (data <= 25)
    return free_raw, occ_mask, res, ox, oy


def load_yaml_map_to_arrays(yaml_path):
    """Baca file map .yaml + .pgm standar ROS 2 ke (free_mask, occ_mask, res, ox, oy)."""
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)

    img_rel = meta['image']
    img_path = (
        img_rel if os.path.isabs(img_rel)
        else os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_rel)
    )
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f'Gagal membaca image map: {img_path}')

    # Baris 0 pada OccupancyGrid berada di origin_y (bawah gambar)
    grid = np.flipud(img)
    res = float(meta['resolution'])
    ox = float(meta['origin'][0])
    oy = float(meta['origin'][1])
    negate = int(meta.get('negate', 0))
    occ_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.25))

    if negate:
        occ_prob = grid.astype(np.float32) / 255.0
    else:
        occ_prob = (255.0 - grid.astype(np.float32)) / 255.0

    occ_mask = occ_prob >= occ_thresh
    free_raw = occ_prob <= free_thresh
    return free_raw, occ_mask, res, ox, oy


# ======================================================================
# 2. AUTO-GENERATE ORTHOGONAL RIGID GRAPH
# ======================================================================

def _select_axis_lines(scores, safe_counts, res, min_clearance, step_px, min_sep_px):
    """Pilih indeks baris/kolom lurus yang menggabungkan tengah lorong + grid seragam."""
    min_run_px = max(4, int(round(0.55 / res)))
    valid_idx = np.where(safe_counts >= min_run_px)[0]
    if len(valid_idx) == 0:
        return []

    candidates = set(range(int(valid_idx[0]), int(valid_idx[-1]) + 1, step_px))

    # Tambahkan puncak lokal clearance agar tengah pintu/koridor sempit selalu terpilih
    n = len(scores)
    for i in range(1, n - 1):
        if (
            safe_counts[i] >= min_run_px
            and scores[i] > min_clearance
            and scores[i] >= scores[i - 1]
            and scores[i] >= scores[i + 1]
        ):
            candidates.add(i)

    # Non-maximum suppression berbasis skor clearance tertinggi
    cand_sorted = sorted(candidates, key=lambda idx: (scores[idx], safe_counts[idx]), reverse=True)
    picked = []
    for c in cand_sorted:
        if all(abs(c - p) >= min_sep_px for p in picked):
            picked.append(c)
    picked.sort()

    # Isi celah terlalu lebar (> 1.45 * step_px) di ruang terbuka agar ada alternatif jalur
    filled = list(picked)
    for a, b in zip(picked, picked[1:]):
        if b - a > int(round(step_px * 1.45)):
            n_div = max(2, int(round((b - a) / step_px)))
            for k in range(1, n_div):
                c = a + int(round(k * (b - a) / n_div))
                if safe_counts[c] >= min_run_px:
                    filled.append(c)

    return sorted(set(filled))


def _find_4conn_pixel_bridge(safe, clearance, src_pixels, dst_pixels_set):
    """
    Cari jalur piksel 4-connected (murni ortogonal 90°) terpendek dengan penalti belokan
    di dalam mask `safe` untuk menjembatani dua komponen graph yang terpisah celah/belokan.
    """
    h, w = safe.shape
    dirs = [(0, 1), (0, -1), (1, 0), (-1, 0)]  # dy, dx
    INF = 1e18
    best_cost = {}
    parent = {}
    pq = []

    for iy, ix in src_pixels:
        for d_idx in range(4):
            state = (iy, ix, d_idx)
            best_cost[state] = 0.0
            parent[state] = None
            heapq.heappush(pq, (0.0, iy, ix, d_idx))

    goal_state = None
    while pq:
        cost, iy, ix, d_idx = heapq.heappop(pq)
        if cost > best_cost.get((iy, ix, d_idx), INF):
            continue
        if (iy, ix) in dst_pixels_set:
            goal_state = (iy, ix, d_idx)
            break

        for nd_idx, (dy, dx) in enumerate(dirs):
            # Hindari putar balik 180 derajat
            if (dy == -dirs[d_idx][0]) and (dx == -dirs[d_idx][1]):
                continue
            ny, nx = iy + dy, ix + dx
            if 0 <= ny < h and 0 <= nx < w and safe[ny, nx]:
                turn_cost = 6.0 if nd_idx != d_idx else 0.0
                # Sedikit preferensi ke piksel dengan clearance lebih lega
                wall_bonus = max(0.0, 1.5 - float(clearance[ny, nx])) * 0.15
                ncost = cost + 1.0 + turn_cost + wall_bonus
                nstate = (ny, nx, nd_idx)
                if ncost < best_cost.get(nstate, INF):
                    best_cost[nstate] = ncost
                    parent[nstate] = (iy, ix, d_idx)
                    heapq.heappush(pq, (ncost, ny, nx, nd_idx))

    if goal_state is None:
        return []

    # Rekonstruksi piksel lalu ambil hanya titik awal, titik belok 90°, dan titik akhir
    pts = []
    cur = goal_state
    while cur is not None:
        pts.append((cur[1], cur[0]))  # (ix, iy)
        cur = parent[cur]
    pts.reverse()

    if len(pts) <= 2:
        return pts

    corners = [pts[0]]
    for i in range(1, len(pts) - 1):
        dx1 = pts[i][0] - pts[i - 1][0]
        dy1 = pts[i][1] - pts[i - 1][1]
        dx2 = pts[i + 1][0] - pts[i][0]
        dy2 = pts[i + 1][1] - pts[i][1]
        if (dx1, dy1) != (dx2, dy2):
            corners.append(pts[i])
    corners.append(pts[-1])
    return corners


def generate_orthogonal_graph(
    free_raw,
    occ_mask,
    resolution,
    origin_x,
    origin_y,
    grid_spacing=1.5,
    min_clearance=0.52,
    min_line_sep=0.90,
):
    """
    Generate graph ortogonal lurus (sudut 90°) dari data peta OccupancyGrid.

    Returns
    -------
    dict dengan key:
      - 'nodes': dict[int, dict] -> {id: {'id', 'x', 'y', 'ix', 'iy', 'clearance'}}
      - 'adj': dict[int, set[int]] -> adjacency tak berarah (bidirectional default)
      - 'edges': list[tuple[int, int]] -> pasangan (u, v) dengan u < v
      - 'effective_clearance': float
    """
    h, w = free_raw.shape
    kernel = np.ones((3, 3), np.uint8)
    # Tutup bintik unknown 1-piksel pada peta SLAM tanpa menggeser dinding occupied
    free_closed = cv2.morphologyEx(free_raw.astype(np.uint8), cv2.MORPH_CLOSE, kernel).astype(bool)
    free = free_closed & (~occ_mask)

    clearance = distance_transform_edt(free) * resolution

    # Adaptasi clearance jika koridor SLAM sedikit lebih sempit dari default
    effective_clearance = float(min_clearance)
    safe = clearance >= effective_clearance
    min_cells_needed = max(40, int(0.8 / (resolution * resolution)))
    if int(safe.sum()) < min_cells_needed:
        for fallback_c in (0.46, 0.42, 0.36):
            cand_safe = clearance >= fallback_c
            if int(cand_safe.sum()) >= min_cells_needed:
                safe = cand_safe
                effective_clearance = fallback_c
                break

    if int(safe.sum()) == 0:
        return {'nodes': {}, 'adj': {}, 'edges': [], 'effective_clearance': effective_clearance}

    safe_clearance = np.where(safe, clearance, 0.0)
    col_scores = np.percentile(safe_clearance, 90, axis=0)
    row_scores = np.percentile(safe_clearance, 90, axis=1)

    step_px = max(8, int(round(grid_spacing / resolution)))
    min_sep_px = max(6, int(round(min_line_sep / resolution)))

    xs = _select_axis_lines(col_scores, safe.sum(axis=0), resolution, effective_clearance, step_px, min_sep_px)
    ys = _select_axis_lines(row_scores, safe.sum(axis=1), resolution, effective_clearance, step_px, min_sep_px)

    pixel_to_nid = {}
    raw_nodes = {}
    raw_adj = {}

    def get_or_create_node(ix, iy):
        key = (int(ix), int(iy))
        if key not in pixel_to_nid:
            nid = len(raw_nodes)
            pixel_to_nid[key] = nid
            raw_nodes[nid] = {
                'id': nid,
                'ix': int(ix),
                'iy': int(iy),
                'x': float(origin_x + (ix + 0.5) * resolution),
                'y': float(origin_y + (iy + 0.5) * resolution),
                'clearance': float(clearance[iy, ix]),
            }
            raw_adj[nid] = set()
        return pixel_to_nid[key]

    def add_undirected_edge(u, v):
        if u != v:
            raw_adj[u].add(v)
            raw_adj[v].add(u)

    # 1) Bangun garis horizontal sepanjang setiap baris y terpilih
    spur_min_px = int(round(0.85 / resolution))
    margin_px = max(2, int(round(0.20 / resolution)))

    for iy in ys:
        row_safe = safe[iy, :]
        in_run, start = False, 0
        for ix in range(w + 1):
            is_s = ix < w and bool(row_safe[ix])
            if is_s and not in_run:
                in_run, start = True, ix
            elif not is_s and in_run:
                in_run = False
                end = ix - 1
                pts = [x for x in xs if start <= x <= end]
                # Tambahkan spur ujung koridor hanya jika segmen ini sudah terhubung ke minimal 1 garis X
                if pts:
                    if (pts[0] - start) >= spur_min_px:
                        pts = [start + margin_px] + pts
                    if (end - pts[-1]) >= spur_min_px:
                        pts = pts + [end - margin_px]
                for a, b in zip(pts, pts[1:]):
                    add_undirected_edge(get_or_create_node(a, iy), get_or_create_node(b, iy))

    # 2) Bangun garis vertikal sepanjang setiap kolom x terpilih
    for ix in xs:
        col_safe = safe[:, ix]
        in_run, start = False, 0
        for iy in range(h + 1):
            is_s = iy < h and bool(col_safe[iy])
            if is_s and not in_run:
                in_run, start = True, iy
            elif not is_s and in_run:
                in_run = False
                end = iy - 1
                pts = [y for y in ys if start <= y <= end]
                if pts:
                    if (pts[0] - start) >= spur_min_px:
                        pts = [start + margin_px] + pts
                    if (end - pts[-1]) >= spur_min_px:
                        pts = pts + [end - margin_px]
                for a, b in zip(pts, pts[1:]):
                    add_undirected_edge(get_or_create_node(ix, a), get_or_create_node(ix, b))

    # Fallback jika koridor tunggal belum punya perpotongan X-Y
    if not raw_nodes and xs and ys:
        best_iy, best_ix = np.unravel_index(np.argmax(safe_clearance), safe_clearance.shape)
        get_or_create_node(best_ix, best_iy)

    # 3) Jembatani komponen graph yang berada pada region 4-connected `safe` yang sama
    cross_struct = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.int32)
    region_labels, _ = nd_label(safe, structure=cross_struct)

    def compute_components():
        vis = set()
        comps = []
        for nid in raw_nodes:
            if nid not in vis and raw_adj[nid]:
                q = deque([nid])
                vis.add(nid)
                comp = []
                while q:
                    u = q.popleft()
                    comp.append(u)
                    for v in raw_adj[u]:
                        if v not in vis:
                            vis.add(v)
                            q.append(v)
                comps.append(comp)
        comps.sort(key=len, reverse=True)
        return comps

    # Ulangi bridging per region safe sampai semua sub-komponen di region yang sama menyatu
    for _ in range(12):
        comps = compute_components()
        if len(comps) <= 1:
            break
        merged_any = False
        # Kelompokkan komponen berdasarkan label region 4-connected
        by_region = {}
        for comp in comps:
            n0 = raw_nodes[comp[0]]
            reg = int(region_labels[n0['iy'], n0['ix']])
            if reg > 0:
                by_region.setdefault(reg, []).append(comp)

        for reg, reg_comps in by_region.items():
            if len(reg_comps) <= 1:
                continue
            main_comp = reg_comps[0]
            dst_pixels = {(raw_nodes[n]['iy'], raw_nodes[n]['ix']) for n in main_comp}
            other_comp = reg_comps[1]
            src_pixels = [(raw_nodes[n]['iy'], raw_nodes[n]['ix']) for n in other_comp]
            corners = _find_4conn_pixel_bridge(safe, clearance, src_pixels, dst_pixels)
            if len(corners) >= 2:
                prev_nid = get_or_create_node(corners[0][0], corners[0][1])
                for c_ix, c_iy in corners[1:]:
                    cur_nid = get_or_create_node(c_ix, c_iy)
                    add_undirected_edge(prev_nid, cur_nid)
                    prev_nid = cur_nid
                merged_any = True
                break
        if not merged_any:
            break

    # 4) Ambil komponen utama terbesar agar seluruh node di dalam ruangan terhubung 100%
    #    (mengabaikan pantulan kaca LiDAR di luar dinding ruangan pada peta SLAM)
    final_comps = compute_components()
    if not final_comps:
        kept_old_ids = sorted(raw_nodes.keys())
    else:
        kept_old_ids = list(final_comps[0])

    kept_set = set(kept_old_ids)
    # Urutkan dari bawah ke atas (y), lalu kiri ke kanan (x) agar penomoran mudah dibaca di RViz
    kept_sorted = sorted(
        kept_set,
        key=lambda nid: (round(raw_nodes[nid]['y'], 2), round(raw_nodes[nid]['x'], 2))
    )

    old_to_new = {old_id: new_id for new_id, old_id in enumerate(kept_sorted)}
    nodes = {}
    adj = {}
    for old_id in kept_sorted:
        new_id = old_to_new[old_id]
        nd = dict(raw_nodes[old_id])
        nd['id'] = new_id
        nodes[new_id] = nd
        adj[new_id] = {old_to_new[nb] for nb in raw_adj[old_id] if nb in old_to_new}

    edges = sorted({(min(u, v), max(u, v)) for u, nbs in adj.items() for v in nbs})
    return {
        'nodes': nodes,
        'adj': adj,
        'edges': edges,
        'effective_clearance': effective_clearance,
    }


# ======================================================================
# 3. PENCARIAN K ALTERNATIF JALUR LURUS (YEN'S K-SHORTEST PATHS)
# ======================================================================

def _edge_direction(n1, n2):
    """Kembalikan arah diskrit (dx_sign, dy_sign) untuk deteksi belokan 90°."""
    dx = n2['x'] - n1['x']
    dy = n2['y'] - n1['y']
    if abs(dx) >= abs(dy):
        return (1 if dx >= 0 else -1, 0)
    return (0, 1 if dy >= 0 else -1)


def count_route_metrics(nodes, path_ids):
    """Hitung panjang total (meter) dan jumlah belokan untuk urutan node_ids."""
    if len(path_ids) < 2:
        return 0.0, 0
    dist = 0.0
    dirs = []
    for a, b in zip(path_ids, path_ids[1:]):
        na, nb = nodes[a], nodes[b]
        dist += math.hypot(nb['x'] - na['x'], nb['y'] - na['y'])
        dirs.append(_edge_direction(na, nb))
    turns = sum(1 for d1, d2 in zip(dirs, dirs[1:]) if d1 != d2)
    return dist, turns


def _dijkstra_turn_aware(nodes, adj, start_id, goal_id, banned_nodes, banned_edges, turn_penalty):
    """Shortest path dengan penalti belokan agar jalur lurus diprioritaskan."""
    if start_id in banned_nodes or goal_id in banned_nodes:
        return None, float('inf')

    INF = float('inf')
    # State: (node_id, prev_dir) di mana prev_dir = None pada node awal
    best = {(start_id, None): 0.0}
    parent = {(start_id, None): None}
    pq = [(0.0, 0, start_id, None)]
    tie = 0

    goal_state = None
    goal_cost = INF

    while pq:
        cost, _, u, pdir = heapq.heappop(pq)
        if cost > best.get((u, pdir), INF):
            continue
        if u == goal_id:
            goal_state = (u, pdir)
            goal_cost = cost
            break

        nu = nodes[u]
        for v in adj.get(u, ()):
            if v in banned_nodes:
                continue
            if (u, v) in banned_edges or (v, u) in banned_edges:
                continue
            nv = nodes[v]
            ndir = _edge_direction(nu, nv)
            # Cegah U-turn langsung ke node sebelumnya
            if pdir is not None and ndir == (-pdir[0], -pdir[1]):
                continue
            seg_len = math.hypot(nv['x'] - nu['x'], nv['y'] - nu['y'])
            t_pen = turn_penalty if (pdir is not None and ndir != pdir) else 0.0
            ncost = cost + seg_len + t_pen
            nstate = (v, ndir)
            if ncost < best.get(nstate, INF):
                best[nstate] = ncost
                parent[nstate] = (u, pdir)
                tie += 1
                heapq.heappush(pq, (ncost, tie, v, ndir))

    if goal_state is None:
        return None, INF

    path = []
    cur = goal_state
    while cur is not None:
        path.append(cur[0])
        cur = parent[cur]
    path.reverse()

    # Pastikan loopless (tidak mengunjungi node yang sama 2x)
    if len(set(path)) != len(path):
        return None, INF
    return path, goal_cost


def find_k_orthogonal_routes(nodes, adj, start_id, goal_id, k=3, turn_penalty=0.45):
    """
    Cari hingga `k` alternatif jalur bebas-loop terbaik antara `start_id` dan `goal_id`
    menggunakan Yen's K-Shortest Paths + filter keragaman koridor.
    """
    if start_id == goal_id or start_id not in nodes or goal_id not in nodes:
        return []

    first_path, first_cost = _dijkstra_turn_aware(
        nodes, adj, start_id, goal_id, set(), set(), turn_penalty
    )
    if first_path is None:
        return []

    max_pool = max(k * 4, 10)
    accepted_paths = [(first_cost, first_path)]
    candidates_pq = []
    seen_tuples = {tuple(first_path)}
    tie = 0

    for idx_k in range(1, max_pool):
        prev_path = accepted_paths[idx_k - 1][1]

        for i in range(len(prev_path) - 1):
            spur_node = prev_path[i]
            root_path = prev_path[: i + 1]

            # Hitung cost dari root_path
            root_dist, root_turns = count_route_metrics(nodes, root_path)
            root_cost = root_dist + turn_penalty * root_turns

            banned_edges = set()
            for _, p in accepted_paths:
                if len(p) > i and p[: i + 1] == root_path:
                    banned_edges.add((p[i], p[i + 1]))

            banned_nodes = set(root_path[:-1])

            spur_path, _ = _dijkstra_turn_aware(
                nodes, adj, spur_node, goal_id, banned_nodes, banned_edges, turn_penalty
            )
            if spur_path is not None:
                total_path = root_path[:-1] + spur_path
                t_key = tuple(total_path)
                if t_key not in seen_tuples and len(set(total_path)) == len(total_path):
                    seen_tuples.add(t_key)
                    dist_m, n_turns = count_route_metrics(nodes, total_path)
                    # Penalti tambahan bila berbelok tepat di sambungan root->spur
                    total_cost = dist_m + turn_penalty * n_turns
                    tie += 1
                    heapq.heappush(candidates_pq, (total_cost, tie, total_path))

        if not candidates_pq:
            break

        best_cand_cost, _, best_cand_path = heapq.heappop(candidates_pq)
        accepted_paths.append((best_cand_cost, best_cand_path))

    # Pilih hingga k jalur dengan memprioritaskan jalur yang melewati koridor berbeda
    def path_edge_set(p):
        return {(min(a, b), max(a, b)) for a, b in zip(p, p[1:])}

    diverse = []
    deferred = []
    for cost, p in accepted_paths:
        eset = path_edge_set(p)
        is_distinct = True
        for _, prev_p, prev_eset in diverse:
            union_len = len(eset | prev_eset)
            overlap = (len(eset & prev_eset) / union_len) if union_len else 1.0
            if overlap > 0.78:
                is_distinct = False
                break
        if is_distinct:
            diverse.append((cost, p, eset))
        else:
            deferred.append((cost, p, eset))
        if len(diverse) >= k:
            break

    for item in deferred:
        if len(diverse) >= k:
            break
        diverse.append(item)

    results = []
    for rank, (_, p, _) in enumerate(diverse[:k], start=1):
        dist_m, n_turns = count_route_metrics(nodes, p)
        results.append({
            'rank': rank,
            'node_ids': p,
            'coords': [(nodes[nid]['x'], nodes[nid]['y']) for nid in p],
            'distance_m': dist_m,
            'num_turns': n_turns,
        })
    return results


# ======================================================================
# 4. SNAP TITIK PERHENTIAN & EKSPOR LOCKED GEOJSON UNTUK NAV2_ROUTE
# ======================================================================

def find_nearest_graph_node(nodes, x, y, max_dist=3.5):
    """Cari node graph terdekat dari koordinat klik (x, y) di RViz."""
    best_id = None
    best_dist = float('inf')
    for nid, nd in nodes.items():
        d = math.hypot(nd['x'] - x, nd['y'] - y)
        if d < best_dist:
            best_dist = d
            best_id = nid
    if best_id is not None and best_dist <= max_dist:
        return best_id, best_dist
    return None, best_dist


def simplify_route_node_chain(base_nodes, node_chain, must_keep_ids):
    """
    Sederhanakan node perantara yang segaris lurus (collinear) kecuali:
    - ujung awal & akhir rute,
    - node yang menjadi Station atau persimpangan antar rute (`must_keep_ids`),
    - titik belok 90°.
    """
    if len(node_chain) <= 2:
        return list(node_chain)

    simplified = [node_chain[0]]
    for i in range(1, len(node_chain) - 1):
        prev_id = simplified[-1]
        cur_id = node_chain[i]
        next_id = node_chain[i + 1]
        if cur_id in must_keep_ids:
            simplified.append(cur_id)
            continue
        d1 = _edge_direction(base_nodes[prev_id], base_nodes[cur_id])
        d2 = _edge_direction(base_nodes[cur_id], base_nodes[next_id])
        if d1 != d2:
            simplified.append(cur_id)
    simplified.append(node_chain[-1])
    return simplified


def export_locked_geojson(base_nodes, stations, selected_routes, geojson_path, metadata_path=None):
    """
    Bangun dan simpan GeoJSON resmi yang berisi HANYA jalur-jalur pilihan user
    antar Station untuk di-load ke `nav2_route` (`route_server`).

    Parameters
    ----------
    base_nodes : dict[int, dict]
    stations : list[dict]
        [{'station_id': 0, 'name': 'Station A', 'base_node_id': 12}, ...]
    selected_routes : list[dict]
        [{'from_station': 0, 'to_station': 1, 'bidirectional': True, 'node_ids': [...]}, ...]
    geojson_path : str
    metadata_path : str | None

    Returns
    -------
    dict metadata yang memetakan station_id -> geojson_node_id
    """
    must_keep = {st['base_node_id'] for st in stations}

    # Hitung frekuensi kemunculan node di seluruh rute terpilih untuk mendeteksi titik temu/junction
    visit_degree = {}
    for rt in selected_routes:
        chain = rt['node_ids']
        for idx, nid in enumerate(chain):
            neighbors = visit_degree.setdefault(nid, set())
            if idx > 0:
                neighbors.add(chain[idx - 1])
            if idx + 1 < len(chain):
                neighbors.add(chain[idx + 1])
    for nid, nbs in visit_degree.items():
        if len(nbs) >= 3:
            must_keep.add(nid)

    directed_edges = []
    seen_directed = set()
    used_base_nodes = set(must_keep)

    for rt in selected_routes:
        simp = simplify_route_node_chain(base_nodes, rt['node_ids'], must_keep)
        used_base_nodes.update(simp)
        for u, v in zip(simp, simp[1:]):
            if (u, v) not in seen_directed:
                seen_directed.add((u, v))
                directed_edges.append((u, v))
            if rt.get('bidirectional', True) and (v, u) not in seen_directed:
                seen_directed.add((v, u))
                directed_edges.append((v, u))

    # Petakan base_node_id -> geojson_node_id mulai dari 0 (Station mendapat ID pertama secara berurutan)
    station_base_ordered = []
    for st in stations:
        if st['base_node_id'] not in station_base_ordered:
            station_base_ordered.append(st['base_node_id'])

    other_base_ordered = sorted(used_base_nodes - set(station_base_ordered))
    all_ordered_base = station_base_ordered + other_base_ordered
    base_to_geo = {bid: gid for gid, bid in enumerate(all_ordered_base)}

    features = []
    for bid in all_ordered_base:
        gid = base_to_geo[bid]
        nd = base_nodes[bid]
        features.append({
            'type': 'Feature',
            'properties': {
                'id': gid,
                'frame': 'map',
            },
            'geometry': {
                'type': 'Point',
                'coordinates': [round(nd['x'], 4), round(nd['y'], 4)],
            },
        })

    edge_base_id = len(all_ordered_base)
    for idx, (bu, bv) in enumerate(directed_edges):
        gu, gv = base_to_geo[bu], base_to_geo[bv]
        nu, nv = base_nodes[bu], base_nodes[bv]
        features.append({
            'type': 'Feature',
            'properties': {
                'id': edge_base_id + idx,
                'startid': gu,
                'endid': gv,
            },
            'geometry': {
                'type': 'MultiLineString',
                'coordinates': [[
                    [round(nu['x'], 4), round(nu['y'], 4)],
                    [round(nv['x'], 4), round(nv['y'], 4)],
                ]],
            },
        })

    geojson_obj = {
        'type': 'FeatureCollection',
        'name': 'follow_route_locked_graph',
        'features': features,
    }

    os.makedirs(os.path.dirname(os.path.abspath(geojson_path)), exist_ok=True)
    with open(geojson_path, 'w', encoding='utf-8') as f:
        json.dump(geojson_obj, f, indent=2)

    stations_meta = []
    for st in stations:
        bid = st['base_node_id']
        nd = base_nodes[bid]
        stations_meta.append({
            'station_id': st['station_id'],
            'name': st['name'],
            'geojson_node_id': base_to_geo[bid],
            'x': round(nd['x'], 4),
            'y': round(nd['y'], 4),
        })

    routes_meta = []
    for rt in selected_routes:
        simp = simplify_route_node_chain(base_nodes, rt['node_ids'], must_keep)
        dist_m, n_turns = count_route_metrics(base_nodes, simp)
        routes_meta.append({
            'from_station': rt['from_station'],
            'to_station': rt['to_station'],
            'bidirectional': bool(rt.get('bidirectional', True)),
            'geojson_node_ids': [base_to_geo[b] for b in simp],
            'distance_m': round(dist_m, 3),
            'num_turns': n_turns,
        })

    meta_obj = {
        'geojson_path': os.path.abspath(geojson_path),
        'num_geojson_nodes': len(all_ordered_base),
        'num_geojson_edges': len(directed_edges),
        'stations': stations_meta,
        'routes': routes_meta,
    }

    if metadata_path is None:
        metadata_path = os.path.splitext(geojson_path)[0] + '.stations.json'
    with open(metadata_path, 'w', encoding='utf-8') as f:
        json.dump(meta_obj, f, indent=2)

    return meta_obj


# ======================================================================
# 5. SEGMENTASI RUTE LURUS (STOP & ROTATE PER BELOKAN 90°)
# ======================================================================

def normalize_angle(rad: float) -> float:
    """Normalisasi sudut ke rentang [-pi, pi]."""
    return math.atan2(math.sin(rad), math.cos(rad))


def extract_route_corners(route_result, angle_thresh_rad: float = 0.25):
    """
    Ekstrak titik-titik sudut (corners) dari hasil ComputeRoute dengan menggabungkan
    node berurutan yang segaris lurus sehingga belokan 90° menjadi batas antar-segmen.

    Returns
    -------
    list[tuple[float, float, int]] : [(x, y, node_id), ...]
    """
    raw_pts = []
    nodes = getattr(getattr(route_result, 'route', None), 'nodes', [])
    if len(nodes) >= 2:
        for nd in nodes:
            raw_pts.append((float(nd.position.x), float(nd.position.y), int(nd.nodeid)))
    else:
        poses = getattr(getattr(route_result, 'path', None), 'poses', [])
        if len(poses) >= 2:
            raw_pts.append((float(poses[0].pose.position.x), float(poses[0].pose.position.y), -1))
            raw_pts.append((float(poses[-1].pose.position.x), float(poses[-1].pose.position.y), -1))

    if len(raw_pts) <= 2:
        return raw_pts

    corners = [raw_pts[0]]
    for i in range(1, len(raw_pts) - 1):
        ax, ay, _ = corners[-1]
        bx, by, bid = raw_pts[i]
        cx, cy, _ = raw_pts[i + 1]
        if math.hypot(bx - ax, by - ay) < 0.05 or math.hypot(cx - bx, cy - by) < 0.05:
            continue
        ang1 = math.atan2(by - ay, bx - ax)
        ang2 = math.atan2(cy - by, cx - bx)
        if abs(normalize_angle(ang2 - ang1)) >= angle_thresh_rad:
            corners.append((bx, by, bid))
    corners.append(raw_pts[-1])
    return corners


def trim_corners_from_robot_pose(corners, rx: float, ry: float, arrival_tol: float = 0.22):
    """
    Proyeksikan posisi robot sekarang ke segmen awal agar robot tidak mundur
    ke node belakang ketika sudah berada di depan node awal / di tengah segmen.
    """
    pts = list(corners)
    while len(pts) >= 2:
        ax, ay, aid = pts[0]
        bx, by, _ = pts[1]
        dx, dy = bx - ax, by - ay
        seg_len = math.hypot(dx, dy)
        if seg_len < 0.05:
            pts.pop(0)
            continue

        # Jika tujuan akhir segmen ini sudah sangat dekat (< arrival_tol) dan masih ada segmen berikut
        if len(pts) >= 3 and math.hypot(bx - rx, by - ry) < arrival_tol:
            pts.pop(0)
            continue

        t = ((rx - ax) * dx + (ry - ay) * dy) / (seg_len * seg_len)
        px = ax + t * dx
        py = ay + t * dy
        d_perp = math.hypot(rx - px, ry - py)

        if t > 0.0 and d_perp < 0.75:
            if t >= 1.0 - (arrival_tol / seg_len):
                if len(pts) >= 3:
                    pts.pop(0)
                    continue
                # Tinggal segmen terakhir namun sudah dekat tujuan
                break
            if t > 0.02:
                pts[0] = (px, py, aid)
        break
    return pts


def build_densified_segment_points(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    robot_xy=None,
    density: float = 0.10,
    extend_dist: float = 0.28,
):
    """
    Buat daftar titik padat (x, y, yaw) untuk satu segmen lurus `(ax, ay) -> (bx, by)`.
    • Jika offset lateral robot kecil (<= 0.30 m), jaga arah koridor ortogonal murni
      tanpa belokan miring pendek yang memicu salah heading di awal segmen.
    • Perpanjang ujung path virtual sejauh `extend_dist` (default 0.28 m) melewati `(bx, by)`
      agar DWBLocalPlanner (`xy_goal_tolerance: 0.25`) tidak mengerem/berhenti prematur
      sebelum robot benar-benar tiba di titik sudut/station `(bx, by)`.
    """
    dx, dy = bx - ax, by - ay
    seg_len = math.hypot(dx, dy)
    if seg_len < 1e-4:
        return [], 0.0

    seg_yaw = math.atan2(dy, dx)
    ux, uy = dx / seg_len, dy / seg_len

    waypoints = []
    if robot_xy is not None:
        rx, ry = robot_xy
        d_to_end = math.hypot(bx - rx, by - ry)
        if d_to_end < 0.14:
            return [], seg_yaw

        t = (rx - ax) * ux + (ry - ay) * uy
        t_clamped = max(0.0, min(seg_len, t))
        proj_x = ax + t_clamped * ux
        proj_y = ay + t_clamped * uy
        d_perp = math.hypot(rx - proj_x, ry - proj_y)

        if d_perp <= 0.30 and t >= -0.35:
            # Dekat garis graph: arahkan halus dari posisi robot langsung ke koridor lurus
            waypoints.append((rx, ry))
            rem_len = seg_len - t_clamped
            if d_perp > 0.06 and rem_len > 0.90:
                # Rejoin landai 0.85m ke depan supaya sudut < 5° terhadap seg_yaw
                rejoin_s = t_clamped + 0.85
                waypoints.append((ax + rejoin_s * ux, ay + rejoin_s * uy))
        else:
            waypoints.append((rx, ry))
            rejoin_s = min(seg_len, max(t_clamped, 0.0) + min(0.90, 0.6 * seg_len))
            if seg_len - rejoin_s > 0.30:
                waypoints.append((ax + rejoin_s * ux, ay + rejoin_s * uy))
    else:
        waypoints.append((ax, ay))

    waypoints.append((bx, by))
    if extend_dist > 0.02:
        waypoints.append((bx + extend_dist * ux, by + extend_dist * uy))

    # Densify setiap sub-potongan
    dense_xy = []
    for p0, p1 in zip(waypoints, waypoints[1:]):
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if dist < 1e-4:
            continue
        n_steps = max(2, int(math.ceil(dist / density)))
        for k in range(n_steps):
            frac = k / n_steps
            dense_xy.append((p0[0] + frac * (p1[0] - p0[0]), p0[1] + frac * (p1[1] - p0[1])))
    dense_xy.append(waypoints[-1])

    if len(dense_xy) < 2:
        return [], seg_yaw

    dense_poses = []
    last_yaw = seg_yaw
    for i, (px, py) in enumerate(dense_xy):
        if i + 1 < len(dense_xy):
            ddx = dense_xy[i + 1][0] - px
            ddy = dense_xy[i + 1][1] - py
            if math.hypot(ddx, ddy) > 1e-4:
                last_yaw = math.atan2(ddy, ddx)
        dense_poses.append((px, py, last_yaw))

    # Samakan titik referensi heading awal dengan forward_sampling_distance (0.5m) milik RotationShimController
    init_yaw = seg_yaw
    x0, y0 = dense_xy[0]
    for px, py in dense_xy[1:]:
        if math.hypot(px - x0, py - y0) >= 0.50:
            init_yaw = math.atan2(py - y0, px - x0)
            break
    else:
        init_yaw = math.atan2(dense_xy[-1][1] - y0, dense_xy[-1][0] - x0)

    return dense_poses, init_yaw


def compute_safe_extension_dist(
    map_msg,
    bx: float,
    by: float,
    ux: float,
    uy: float,
    max_ext: float = 0.30,
    safety_radius_m: float = 0.52,
) -> float:
    """
    Hitung panjang perpanjangan virtual `extend_dist` melewati titik target `(bx, by)`
    searah `(ux, uy)` yang dijamin bebas dari dinding pada OccupancyGrid `map_msg`.
    """
    if map_msg is None:
        return max_ext

    w = int(map_msg.info.width)
    h = int(map_msg.info.height)
    res = float(map_msg.info.resolution)
    ox = float(map_msg.info.origin.position.x)
    oy = float(map_msg.info.origin.position.y)
    if w <= 0 or h <= 0 or res <= 0.0:
        return max_ext

    grid = np.asarray(map_msg.data, dtype=np.int16).reshape((h, w))
    rad_px = max(1, int(math.ceil(safety_radius_m / res)))

    best_s = 0.0
    step_m = 0.05
    s = step_m
    while s <= max_ext + 1e-6:
        tx = bx + s * ux
        ty = by + s * uy
        ix = int(math.floor((tx - ox) / res))
        iy = int(math.floor((ty - oy) / res))
        if ix - rad_px < 0 or ix + rad_px >= w or iy - rad_px < 0 or iy + rad_px >= h:
            break
        patch = grid[iy - rad_px: iy + rad_px + 1, ix - rad_px: ix + rad_px + 1]
        if np.any(patch >= 50):
            break
        best_s = s
        s += step_m

    return best_s

