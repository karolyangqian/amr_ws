# README_WEB.md — Panduan Kontrol & Visualisasi `follow_route` AMR via Web (Proof of Concept)

Dokumen ini adalah spesifikasi teknis dan panduan integrasi agar tim **Web Frontend** dan **Robotika** dapat membangun **Proof of Concept (PoC)** pengendalian simulasi algoritma `follow_route` AMR melalui browser dari **laptop lain** (operator), sementara simulasi Gazebo Ignition, model URDF, Nav2, dan `follow_route` tetap berjalan di **laptop host simulasi**.

---

## 1. Ringkasan Proof of Concept (PoC)

### Tujuan
Membuktikan bahwa algoritma `follow_route` (global graph ortogonal 90° + local obstacle avoidance DWB) yang berjalan di simulasi Gazebo pada **Laptop A** dapat dioperasikan dan dipantau sepenuhnya secara *real-time* melalui antarmuka Web dari **Laptop B** menggunakan **`rosbridge_server` (WebSocket)**.

### Ruang Lingkup Input & Output

| Arah | Fitur PoC |
|---|---|
| **Input dari Web (Laptop B → Laptop A)** | • Set **Initial Pose** robot (`x, y, yaw°` atau klik-drag di peta)<br>• **Load** graph/station tersimpan atau **Generate Graph Kaku** baru dari `/map`<br>• Memilih & menampilkan **Station** (klik titik di peta atau pilih ID node + beri nama)<br>• Menampilkan **1–3 alternatif rute** antar-Station (Hijau / Oranye / Magenta) lalu memilih & **mengunci graph**<br>• Memilih tujuan & menjalankan AMR via **`follow_route`** (Stop & Rotate 90° per belokan + `FollowPath`)<br>• **Cancel / Emergency Stop** |
| **Output di Laptop A (Simulasi Host)** | • Model URDF AMR (`amr.urdf.xacro`) bergerak di **Gazebo Ignition** (`indoor.sdf`) & opsional RViz2 mengikuti rute terkunci sambil menghindari obstacle |
| **Output di Web (Laptop B — Operator)** | • Peta 2D `/map` real-time + footprint robot & arah hadap (`yaw°`)<br>• Visualisasi base graph, marker **Station**, alternatif rute, jalur terkunci, **Global Path**, **Local Path DWB** (dan opsional `/scan`)<br>• Posisi robot `(x, y, yaw°)` & **Station terdekat**<br>• Status goal (`IDLE` / `PLANNING` / `ROTATING` / `NAVIGATING` / `ARRIVED` / `FAILED` / `CANCELED`)<br>• Sisa jarak **total rute** & **segmen aktif** (meter), kecepatan linear/angular, segmen `i/N`, progress `%`, dan ETA |

> [!NOTE]
> Dokumen ini **mencakup mode simulasi** (`use_sim_time:=True`). Tidak ada hardware fisik (motor, LiDAR USB, Teensy) yang dijalankan pada PoC ini.

---

## 2. Arsitektur Sistem & Topologi 2 Laptop

Komunikasi lintas laptop menggunakan **`rosbridge_server`** (WebSocket JSON, default port **`9090`**) yang sudah terpasang di **Laptop A** (`ros-humble-rosbridge-suite`). Laptop B **tidak perlu menginstall ROS 2**.

```mermaid
flowchart LR
    subgraph LaptopA["Laptop A — Host Simulasi (Ubuntu 22.04 + ROS 2 Humble)"]
        GZ["Gazebo Ignition<br/>(indoor.sdf + URDF AMR)"]
        BR["ros_gz_bridge<br/>+ EKF + simple_scan_merger"]
        NAV2["Nav2 Stack<br/>(map_server, AMCL,<br/>controller_server DWB,<br/>velocity_smoother, route_server)"]
        ADAPT["follow_route_web_node<br/>(Adapter tipis membungkus<br/>FollowRouteEnvironment)"]
        RBG["rosbridge_websocket<br/>Port 9090 (JSON/WS)"]

        GZ <--> BR
        BR <--> NAV2
        NAV2 <--> ADAPT
        ADAPT <--> RBG
        NAV2 -. "/map, /odometry/filtered,<br/>/local_plan, /scan" .-> RBG
    end

    subgraph LaptopB["Laptop B — Operator / Frontend (OS Bebas)"]
        WEB["Web App Frontend<br/>(React + Vite + HTML5 Canvas<br/>+ roslibjs)"]
    end

    WEB <-->|"ws://IP_LAPTOP_A:9090<br/>(LAN / Wi-Fi)"| RBG
```

### Dua Cara Menjalankan Web Frontend

1. **Opsi 1 — Operator Mode (Paling Mudah untuk Demo)**
   Web app di-serve langsung dari **Laptop A** (`npm run dev -- --host 0.0.0.0` di port `5173`). **Laptop B** cukup membuka browser ke `http://<IP_LAPTOP_A>:5173` tanpa install apa pun.
2. **Opsi 2 — Development Mode (Tim Web Coding Terpisah)**
   Teman mengerjakan frontend secara lokal di **Laptop B** (`http://localhost:5173`), lalu mengarahkan koneksi WebSocket di UI ke `ws://<IP_LAPTOP_A>:9090`.

---

## 3. Prasyarat Sistem

### Laptop A (Host Simulasi)
- OS: **Ubuntu 22.04 LTS** dengan **ROS 2 Humble**
- Workspace `amr_ws` sudah ter-build (`colcon build --symlink-install`)
- Paket **`ros-humble-rosbridge-suite`** (**sudah terinstall** di mesin ini; referensi bila setup di PC lain):
  ```bash
  sudo apt install ros-humble-rosbridge-suite
  ```
- Paket `nav2_route` & `tf2_ros` sudah terinstall
- Firewall mengizinkan port TCP `9090` (dan `5173` jika memakai Operator Mode):
  ```bash
  sudo ufw allow 9090/tcp
  sudo ufw allow 5173/tcp
  ```
- Terhubung di **jaringan LAN / Wi-Fi yang sama** dengan Laptop B (pastikan Wi-Fi tidak mengaktifkan *AP/Client Isolation*)

### Laptop B (Client / Frontend Developer)
- Browser modern (**Chrome / Edge / Firefox**)
- Untuk development frontend saja: **Node.js 18+** dan paket npm `roslib` (`npm install roslib`)
- **Tidak perlu** Ubuntu ataupun ROS 2

---

## 4. Topic, Service & File yang SUDAH ADA di Workspace

Bagian ini mencantumkan interface ROS 2 yang **sudah tersedia** saat `ros2 launch amr_bringup simulation.launch.py` berjalan.

### Tabel A — Topic untuk Subscribe (ROS 2 → Web)

| Topic | Message Type | Rate / QoS | Kegunaan di Web |
|---|---|---|---|
| `/map` | `nav_msgs/msg/OccupancyGrid` | Latched (`TRANSIENT_LOCAL`) | Peta simulasi (`gz_indoor.yaml`: res `0.05` m/px, origin `[-10.3, -10.0, 0.0]`) |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | On-update | Pose AMCL di frame `map`. *Catatan: hanya update saat robot gerak > `0.25 m` atau rotasi > `0.2 rad` (lihat `nav2_params.yaml`)* |
| `/tf` & `/tf_static` | `tf2_msgs/msg/TFMessage` | Stream / Latched | Tree transform `map -> odom -> base_footprint -> base_link` |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | ~30 Hz | Kecepatan aktual `twist.twist.linear.x` (m/s) & `twist.twist.angular.z` (rad/s) dari EKF |
| `/follow_route/markers` | `visualization_msgs/msg/MarkerArray` | 0.5 Hz (`TRANSIENT_LOCAL`) | Visualisasi graph dari `follow_route_env.py` dengan namespace: `base_grid_edges`, `base_grid_nodes`, `base_node_ids`, `candidate_routes` (Hijau/Oranye/Magenta), `candidate_labels`, `locked_route_edges`, `stations`, `station_labels` |
| `/follow_route/global_path` | `nav_msgs/msg/Path` | Latched (`TRANSIENT_LOCAL`) | Global path penuh yang sedang dieksekusi |
| `/local_plan` | `nav_msgs/msg/Path` | ~10 Hz | Trajektori lokal DWB (menunjukkan jalur menghindar obstacle) |
| `/route_graph` | `visualization_msgs/msg/MarkerArray` | On-update | Visualisasi graph internal dari `nav2_route` |
| `/scan` | `sensor_msgs/msg/LaserScan` | ~10 Hz | Hasil *merge* LiDAR depan + belakang dari `simple_scan_merger` (opsional overlay) |
| `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | ~10 Hz | Costmap lokal `10 m × 10 m`, res `0.05 m` (opsional overlay) |
| `/follow_path/_action/feedback` | `nav2_msgs/action/FollowPath_FeedbackMessage` | Saat aktif | `distance_to_goal` & `speed` untuk **1 segmen aktif saja** (reset di tiap belokan 90°) |
| `/follow_path/_action/status` | `action_msgs/msg/GoalStatusArray` | On-change | Status eksekusi action Nav2 `FollowPath` |

> [!TIP]
> Paket `tf2_web_republisher` **tidak terinstall** di mesin ini, sehingga untuk membaca posisi robot real-time yang halus disarankan memakai `/follow_route/web_telemetry` atau `/follow_route/robot_pose` dari node adapter (Bagian 5), bukan mengandalkan `/amcl_pose` saja.

### Tabel B — Topic & Service Kontrol yang Sudah Ada (Web → ROS 2)

| Nama | Tipe | Keterangan |
|---|---|---|
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` (Topic) | Set 2D Pose Estimate awal robot di frame `map` |
| `/clicked_point` | `geometry_msgs/msg/PointStamped` (Topic) | Mengirim titik klik `(x, y)` di frame `map` (dipakai mode interaktif `follow_route_env.py` saat memilih station) |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` (Topic) | Perintah kecepatan masuk ke `velocity_smoother` (untuk E-Stop kirim `0, 0`) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` (Topic) | Perintah kecepatan langsung ke bridge Gazebo |
| `/trigger_route` | `amr_msgs/srv/TriggerRoute` (Service) | **Sudah ada** di `src/subsystems/amr_navigation/amr_navigation/trigger_route_service.py`. Request: `start_node_id` (`int32`), `goal_node_id` (`int32`). Response: `success` (`bool`), `message` (`string`). *Catatan: berjalan **blocking** via subprocess `scripts/follow_route.py` pada graph yang sudah terkunci.* |
| `/map_server/map` | `nav_msgs/srv/GetMap` (Service) | Cara paling andal mengambil static map dari browser tanpa kendala QoS `TRANSIENT_LOCAL` |
| `/route_server/set_route_graph` | `nav2_msgs/srv/SetRouteGraph` (Service) | Live reload file GeoJSON ke `route_server` tanpa restart Nav2 |
| `/local_costmap/clear_entirely_local_costmap` | `nav2_msgs/srv/ClearEntireCostmap` (Service) | Bersihkan local costmap bila diperlukan |

### File Konfigurasi Persistent (Graph & Station Tersimpan)

- `src/subsystems/amr_navigation/config/follow_route_locked.geojson` — Graph resmi format GeoJSON standar `nav2_route` (`Point` untuk node, `MultiLineString` berarah untuk edge).
- `src/subsystems/amr_navigation/config/follow_route_locked.stations.json` — Metadata station & rute yang sudah dikunci.

Contoh struktur `follow_route_locked.stations.json` saat ini:

```json
{
  "geojson_path": ".../config/follow_route_locked.geojson",
  "num_geojson_nodes": 8,
  "num_geojson_edges": 18,
  "stations": [
    { "station_id": 0, "name": "Station_A", "geojson_node_id": 0, "x": 1.875, "y": 3.925 },
    { "station_id": 1, "name": "Station_B", "geojson_node_id": 1, "x": 3.625, "y": 7.775 },
    { "station_id": 2, "name": "Station_C", "geojson_node_id": 2, "x": -0.275, "y": 0.075 }
  ],
  "routes": [
    {
      "from_station": 2,
      "to_station": 1,
      "bidirectional": true,
      "geojson_node_ids": [2, 4, 5, 6, 7, 1],
      "distance_m": 11.6,
      "num_turns": 2
    }
  ]
}
```

---

## 5. Analisis Gap & Spesifikasi Node Web Adapter (`follow_route_web_node`)

### Mengapa Perlu 1 Node Adapter Tipis?
Algoritma inti di `src/subsystems/amr_navigation/amr_navigation/graph_generator.py` dan `follow_route_env.py` **tidak perlu ditulis ulang**. Cukup buat 1 node adapter baru (`follow_route_web_node.py`) yang meng-instantiate `FollowRouteEnvironment(use_sim_time_override=True, start_cli=False)` karena 4 alasan teknis berikut:

1. **Input Terminal (`input()`)**: Fungsi `wait_and_build_base_graph()`, `interactive_select_stations()`, `interactive_select_routes_between_stations()`, dan `operational_navigation_loop()` pada `follow_route_env.py` saat ini menunggu input keyboard terminal.
2. **Pose Robot Kontinu (10 Hz)**: `tf2_web_republisher` tidak terinstall dan `/amcl_pose` jarang update saat gerak pendek. Adapter cukup memanggil `get_robot_pose_map()` (`TF map -> base_footprint`) pada 10 Hz lalu mem-publish ke web.
3. **Sisa Jarak Total & Status Segmen**: `execute_segmented_route()` memecah rute di setiap belokan 90° (`Stop -> Rotate -> FollowPath`). Akibatnya `/follow_path/_action/feedback` ter-reset di setiap segmen. Adapter perlu menghitung & mem-publish **sisa jarak total seluruh rute**, segmen aktif (`i/N`), state rotasi/navigasi, serta hasil akhir goal (`SUCCESS` / `FAILED` / `CANCELED`).
4. **Non-Blocking & Cancel/E-Stop**: Pemanggilan `/trigger_route` bawaan bersifat *blocking* dan belum menyediakan cancel. Adapter menjalankan navigasi di *background thread* sehingga perintah `cancel` tetap responsif dan `rosbridge` tidak macet.

### Kontrak API JSON (Menggunakan `std_msgs/msg/String`)

Memakai `std_msgs/msg/String` berisi JSON membuat kontrak ini **langsung kompatibel** dengan `rosbridge_server` & `roslibjs` tanpa perlu membuat atau mengompilasi `.msg`/`.srv` baru.

#### 1. Command: `/follow_route/web_cmd` (`std_msgs/msg/String`, Web → ROS 2)

| `cmd` | Contoh Payload JSON | Fungsi |
|---|---|---|
| `set_initial_pose` | `{"cmd": "set_initial_pose", "x": 0.0, "y": 0.0, "yaw_deg": 0.0}` | Publish pose awal ke `/initialpose` |
| `generate_graph` | `{"cmd": "generate_graph", "grid_spacing": 1.5, "min_clearance": 0.52}` | Generate orthogonal graph baru dari `/map` |
| `load_saved_graph` | `{"cmd": "load_saved_graph"}` | Muat `follow_route_locked.geojson` & `.stations.json` lalu live-reload ke `route_server` |
| `add_station` | `{"cmd": "add_station", "x": 1.9, "y": 3.9, "name": "Gudang_A"}` *(atau kirim `"base_node_id": 12`)* | Tambah Station (snap otomatis ke node terdekat pada base graph) |
| `remove_station` | `{"cmd": "remove_station", "station_id": 2}` | Hapus Station tertentu |
| `undo_station` | `{"cmd": "undo_station"}` | Hapus Station terakhir yang ditambahkan |
| `preview_routes` | `{"cmd": "preview_routes", "from_station": 0, "to_station": 1, "k": 3}` | Hitung & tampilkan hingga `k` alternatif jalur kaku (`find_k_orthogonal_routes`) |
| `select_route` | `{"cmd": "select_route", "from_station": 0, "to_station": 1, "rank": 1, "bidirectional": true}` | Pilih 1 dari alternatif jalur yang sedang di-preview |
| `lock_graph` | `{"cmd": "lock_graph"}` | Ekspor ke GeoJSON, simpan `.stations.json`, dan live-reload `/route_server/set_route_graph` |
| `start_follow_route` | `{"cmd": "start_follow_route", "goal_station_id": 1, "start_station_id": null}` | Jalankan AMR via `follow_route` (`start_station_id: null` = otomatis dari posisi robot saat ini) |
| `cancel` | `{"cmd": "cancel"}` | Batalkan goal `FollowPath` aktif & kirim kecepatan `0, 0` (E-Stop lunak) |

#### 2. State Graph/Station/Kandidat: `/follow_route/web_state` (`std_msgs/msg/String`, ROS 2 → Web, QoS `TRANSIENT_LOCAL`)

Dipublish setiap kali ada perubahan graph, station, kandidat rute, atau hasil perintah:

```json
{
  "timestamp": 1734680000.12,
  "mode": "candidate_preview",
  "base_graph": {
    "nodes": [{ "id": 0, "x": -0.275, "y": 0.075 }],
    "edges": [[0, 1], [1, 2]]
  },
  "stations": [
    { "station_id": 0, "name": "Station_A", "base_node_id": 5, "geojson_node_id": 0, "x": 1.875, "y": 3.925 }
  ],
  "candidate_routes": [
    {
      "rank": 1,
      "color": "HIJAU",
      "hex": "#1AF240",
      "distance_m": 6.0,
      "num_turns": 1,
      "coords": [[-0.275, 0.075], [1.875, 0.075], [1.875, 3.925]]
    }
  ],
  "selected_routes": [
    { "from_station": 2, "to_station": 0, "bidirectional": true, "distance_m": 6.0, "num_turns": 1 }
  ],
  "locked_edges": [
    [[1.875, 2.975], [1.875, 3.925]]
  ],
  "last_event": { "ok": true, "cmd": "preview_routes", "message": "Ditemukan 3 alternatif jalur." }
}
```

> Nilai `mode` mengikuti `follow_route_env.py`: `"base_select"` | `"candidate_preview"` | `"locked_operational"`.

#### 3. Telemetry Real-Time & Status Goal: `/follow_route/web_telemetry` (`std_msgs/msg/String`, ROS 2 → Web, 5–10 Hz)

```json
{
  "timestamp": 1734680001.25,
  "tf_ready": true,
  "robot_pose": { "x": 1.24, "y": 2.97, "yaw_rad": 0.01, "yaw_deg": 0.6 },
  "nearest_station": { "station_id": 0, "name": "Station_A", "distance_m": 1.14 },
  "velocity": { "linear_x": 0.24, "angular_z": 0.02 },
  "navigation": {
    "status": "NAVIGATING",
    "goal_result": null,
    "start_station": { "station_id": 2, "name": "Station_C" },
    "goal_station": { "station_id": 1, "name": "Station_B" },
    "segment_index": 2,
    "segment_total": 3,
    "distance_total_m": 11.6,
    "distance_remaining_m": 4.35,
    "segment_remaining_m": 0.62,
    "progress_percent": 62.5,
    "eta_sec": 18.1,
    "message": "Segmen 2/3 berjalan (DWB Obstacle Avoidance aktif)"
  }
}
```

- Enum `navigation.status`: `"IDLE"` | `"PLANNING"` | `"ROTATING"` | `"NAVIGATING"` | `"ARRIVED"` | `"FAILED"` | `"CANCELED"`.
- Enum `navigation.goal_result`: `null` (saat idle/berjalan) | `"SUCCESS"` | `"FAILED"` | `"CANCELED"`.

#### 4. Opsional Pose Standar: `/follow_route/robot_pose` (`geometry_msgs/msg/PoseStamped`, 10 Hz)
Berguna bila frontend juga ingin menampilkan pose memakai library visualisasi standar ROS di luar payload JSON.

---

## 6. Desain Alur UI & Fitur Operator di Web Frontend

Tata letak dashboard yang disarankan agar mudah dipakai operator:

- **Top Bar (Header Global)**
  - Input URL WebSocket (`ws://<IP_LAPTOP_A>:9090`), tombol **Connect / Disconnect**, badge status koneksi (Hijau/Merah) + indikator `TF Ready`.
  - Tombol merah besar **STOP / CANCEL** yang selalu terlihat (`cancel` + kirim `cmd_vel` `0, 0`).

- **Area Utama (Kiri/Tengah — Interactive 2D Map Canvas)**
  - Layer urutan gambar (bawah → atas):
    1. Peta `/map` (OccupancyGrid: unknown abu-abu, free putih/terang, wall hitam/gelap)
    2. Base Grid Graph (`edges` garis tipis biru muda, `nodes` titik + ID angka saat mode `base_select`)
    3. Kandidat Rute (`HIJAU #1AF240`, `ORANYE #FF990D`, `MAGENTA #F233E6`) saat mode `candidate_preview`
    4. Jalur Resmi Terkunci (Cyan `#00E0FF`) saat mode `locked_operational`
    5. Global Path (`/follow_route/global_path`) & Local Path DWB (`/local_plan`)
    6. Opsional overlay titik LiDAR `/scan` (titik merah kecil)
    7. Marker **Station** (ikon lingkaran kuning berlabel `[S0] Station_A`)
    8. Footprint Robot AMR **`1.0 m × 1.0 m`** (costmap Nav2 `±0.45 m`) + panah arah hadap (`yaw`)
  - Mendukung pan/zoom dengan mouse wheel & drag.

- **Panel Kontrol (Kanan — Tab / Stepper 4 Langkah)**
  1. **Initial Pose**: Input manual `(x, y, yaw°)` atau mode *Klik & Drag* di peta → tombol **Set Pose**.
  2. **Graph & Station**:
     - Tombol **Load Tersimpan** (`load_saved_graph`) atau **Generate Graph Baru** (`grid_spacing`, default `1.5 m`).
     - Mode klik peta untuk menambah **Station** (input nama opsional), tombol **Undo** & **Hapus**.
  3. **Pilih Rute**:
     - Pilih pasangan `Station Asal` → `Station Tujuan` → klik **Tampilkan Alternatif**.
     - Daftar kartu alternatif menampilkan warna, **Jarak (m)**, dan **Jumlah belokan 90°** + radio button pilihan + checkbox **2 Arah (Pulang-Pergi)**.
     - Tombol **Simpan & Kunci Graph** (`lock_graph`).
  4. **Kontrol `follow_route` & Telemetry**:
     - Dropdown / klik pin Station Tujuan (opsional Station Asal) → tombol besar **Jalankan AMR**.
     - Kartu **Telemetry**: Posisi `(x, y, yaw°)`, Station terdekat, Status Goal (badge warna), Segmen `i/N`, **Sisa Jarak Total (m)**, Kecepatan (`m/s` & `rad/s`), **Progress Bar `%`**, ETA (detik), dan **Log Riwayat Goal** (Sukses/Gagal/Batal + durasi).

---

## 7. Panduan Teknis Frontend (Khusus Developer Web)

### Rekomendasi Stack PoC
- **Framework**: React + Vite (TypeScript atau JavaScript)
- **ROS Client**: `roslib` (`npm install roslib`)
- **Visualisasi Peta**: **HTML5 2D Canvas** kustom
  - *Mengapa bukan `ros2djs`?* `ros2djs` sudah tidak aktif dirawat dan sering bermasalah dengan React/Vite modern. Canvas 2D kustom jauh lebih ringan, presisi, dan mudah menangani klik interaktif (Initial Pose, pilih Station, hover node, drag/zoom).
  - *Bagaimana dengan URDF 3D?* Untuk PoC cepat, visualisasi **URDF 3D berjalan di Gazebo (Laptop A)** sedangkan **Web (Laptop B)** menampilkan peta 2D + footprint robot (`1.0m × 1.0m`). Jika nanti ingin 3D URDF di browser, itu masuk Phase 3 memakai `three` + `urdf-loader`.

### Contoh Integrasi `roslib` Ringkas

```javascript
import ROSLIB from 'roslib';

const ros = new ROSLIB.Ros({ url: 'ws://192.168.1.10:9090' });

ros.on('connection', () => console.log('Terhubung ke rosbridge Laptop A'));
ros.on('error', (err) => console.error('Koneksi error:', err));
ros.on('close', () => console.log('Koneksi tertutup'));

// 1. Ambil static map via service (paling andal dibanding subscribe latched /map)
const getMapSrv = new ROSLIB.Service({
  ros,
  name: '/map_server/map',
  serviceType: 'nav_msgs/srv/GetMap',
});
getMapSrv.callService({}, (res) => {
  const mapMsg = res.map; // { info: { width, height, resolution, origin }, data: [...] }
  drawMapOnCanvas(mapMsg);
});

// 2. Subscribe state graph / station / kandidat rute
const stateTopic = new ROSLIB.Topic({
  ros,
  name: '/follow_route/web_state',
  messageType: 'std_msgs/msg/String',
});
stateTopic.subscribe((msg) => {
  const state = JSON.parse(msg.data);
  console.log('Mode:', state.mode, 'Stations:', state.stations.length);
});

// 3. Subscribe telemetry real-time (posisi, jarak, status goal)
const telemetryTopic = new ROSLIB.Topic({
  ros,
  name: '/follow_route/web_telemetry',
  messageType: 'std_msgs/msg/String',
});
telemetryTopic.subscribe((msg) => {
  const t = JSON.parse(msg.data);
  console.log(t.robot_pose, t.navigation.status, t.navigation.distance_remaining_m);
});

// 4. Kirim perintah ke adapter follow_route
const cmdTopic = new ROSLIB.Topic({
  ros,
  name: '/follow_route/web_cmd',
  messageType: 'std_msgs/msg/String',
});
function sendCmd(payload) {
  cmdTopic.publish(new ROSLIB.Message({ data: JSON.stringify(payload) }));
}
// Contoh: jalankan robot menuju Station 1
sendCmd({ cmd: 'start_follow_route', goal_station_id: 1, start_station_id: null });
```

### Konversi Koordinat World (Frame `map`, meter) ↔ Canvas (pixel)

Sumbu **Y pada ROS mengarah ke ATAS**, sedangkan sumbu **Y pada HTML5 Canvas mengarah ke BAWAH**. Wajib lakukan *flip* sumbu Y agar peta & robot tidak terbalik vertikal:

```javascript
// Parameter dari map.info
const { width, height, resolution, origin } = mapMsg.info;
const ox = origin.position.x; // contoh gz_indoor: -10.3
const oy = origin.position.y; // contoh gz_indoor: -10.0

// World (meter) -> Map Pixel (canvas asli ukuran width x height)
function worldToPixel(wx, wy) {
  const px = (wx - ox) / resolution;
  const py = height - (wy - oy) / resolution;
  return { px, py };
}

// Map Pixel -> World (meter) — dipakai saat operator klik peta untuk Station / Initial Pose
function pixelToWorld(px, py) {
  const wx = px * resolution + ox;
  const wy = (height - py) * resolution + oy;
  return { wx, wy };
}

// Yaw pada ROS (CCW positif) -> sudut rotasi Canvas (CW positif)
const canvasAngle = -yawRad;
```

Pemetaan nilai `OccupancyGrid.data` (indeks baris `row = 0` di bawah / `origin.y`):
- `-1` → **Unknown** (abu-abu, mis. `#808080`)
- `0..25` → **Free** (putih / abu terang, mis. `#F8FAFC`)
- `>= 50` → **Occupied / Dinding** (hitam / biru tua gelap, mis. `#0F172A`)
- Catatan posisi piksel saat render array 1D `data[row * width + col]`: `canvasY = (height - 1 - row)`.

---

## 8. Cara Menjalankan Simulasi & Pengujian 2 Laptop (Runbook)

### Di Laptop A (Host Simulasi)

1. **Cek IP LAN Laptop A & pastikan port `9090` terbuka**:
   ```bash
   hostname -I
   sudo ufw allow 9090/tcp
   ```
   *(Misal didapat IP `192.168.1.10`)*

2. **Terminal 1 — Jalankan Simulasi Gazebo + URDF + Nav2 + `route_server`**:
   ```bash
   cd ~/Documents/rein_amr/amr_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash

   ros2 launch amr_bringup simulation.launch.py
   # Tambahkan use_rviz:=false jika ingin menghemat RAM/CPU di Laptop A
   ```

3. **Terminal 2 — Jalankan `rosbridge_websocket`**:
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
     port:=9090 \
     call_services_in_new_thread:=true
   ```

4. **Terminal 3 — Jalankan Node Adapter Web** *(atau uji cepat via `trigger_route_service.py`)*:
   ```bash
   cd ~/Documents/rein_amr/amr_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash

   # Setelah follow_route_web_node selesai dibuat tim robotika:
   ros2 run amr_navigation follow_route_web_node.py

   # Alternatif sementara (untuk tes Phase 1 dengan graph terkunci):
   # ros2 run amr_navigation trigger_route_service.py
   ```

### Di Laptop B (Operator / Frontend)

1. **Uji konektivitas ke Laptop A**:
   ```bash
   ping 192.168.1.10
   ```
   *(Opsional cek port WebSocket dengan `nc -zv 192.168.1.10 9090` atau langsung dari browser console)*

2. **Buka / Jalankan Web App**:
   - Operator Mode: buka `http://192.168.1.10:5173`
   - Dev Mode: jalankan `npm run dev` di Laptop B lalu isi URL WebSocket `ws://192.168.1.10:9090` dan klik **Connect**.

3. **Skenario Uji End-to-End PoC**:
   1. Peta `gz_indoor` tampil di Laptop B dan posisi URDF terlihat.
   2. Set Initial Pose (jika TF `map -> base_footprint` belum aktif).
   3. Klik **Load Tersimpan** (atau **Generate Graph Baru** → klik 2–3 Station → pilih 1 jalur dari 3 warna → **Simpan & Kunci Graph**).
   4. Pilih Station Tujuan → klik **Jalankan AMR**.
   5. **Verifikasi**: Model URDF bergerak di **Gazebo Laptop A**, sementara di **Web Laptop B** ikon robot ikut bergerak mulus, `distance_remaining_m` turun hingga `0`, dan status akhir berubah menjadi **`ARRIVED` / `SUCCESS`**.

---

## 9. Roadmap Pembagian Kerja

| Phase | Target | Tim Robotika (Laptop A) | Tim Web (Laptop B) |
|---|---|---|---|
| **Phase 1 — MVP Cepat** | Robot jalan antar Station tersimpan dari Web + monitor posisi & status | Jalankan simulasi + `rosbridge` + buat publisher pose/telemetry dasar & wrapper `/trigger_route` (atau `follow_route_web_node` versi awal) | Setup project React+Vite+`roslib`, koneksi WebSocket, render `/map` + robot footprint, dropdown tujuan dari `stations`, tombol **Jalankan**, tampil posisi/jarak/status |
| **Phase 2 — Full PoC Interaktif** | Seluruh alur `follow_route` dikendalikan dari Web | Lengkapi semua `web_cmd` (`generate_graph`, `add_station`, `preview_routes`, `select_route`, `lock_graph`, `set_initial_pose`, `cancel`) di `follow_route_web_node.py` | Stepper UI lengkap, klik peta untuk tambah Station & Initial Pose, preview 3 warna alternatif jalur, tombol **STOP/CANCEL**, riwayat log goal |
| **Phase 3 — Opsional / Polish** | Pengalaman operator lebih lengkap | Aktifkan `amr_discovery` (UDP port `41234`, lihat `src/client/amr_discovery/README.md`) bila butuh auto-detect IP robot | Overlay `/scan` & `/local_plan`, mode multi-goal queue, atau 3D URDF viewer (`three` + `urdf-loader`) |

---

## 10. Troubleshooting & Pitfall Penting

| Masalah | Penyebab Umum | Solusi |
|---|---|---|
| **`/map` kosong di browser** | Topic `/map` memakai QoS `TRANSIENT_LOCAL` (latched), kadang tidak diterima subscriber WebSocket yang masuk belakangan | Panggil service **`/map_server/map`** (`nav_msgs/srv/GetMap`) saat pertama kali terhubung |
| **Gagal connect `ws://<IP>:9090`** | Firewall memblokir port `9090`, atau Wi-Fi mengaktifkan *AP Isolation* | Di Laptop A jalankan `sudo ufw allow 9090/tcp`; gunakan hotspot HP atau router LAN yang tidak mengisolasi klien |
| **WebSocket diblokir browser (`Mixed Content`)** | Halaman web dibuka via **`https://`** tapi `rosbridge` memakai **`ws://`** | Sajikan frontend lewat **`http://`** selama PoC, atau aktifkan argumen `ssl:=true` + sertifikat di `rosbridge_websocket_launch.xml` |
| **TF lookup gagal / pose stuck di adapter** | Adapter tidak memakai waktu simulasi Gazebo (`use_sim_time:=True`) | Pastikan node adapter mendeklarasikan `use_sim_time=True` (bisa pakai helper `detect_sim_time_active()` yang sudah ada di `follow_route_env.py`) |
| **`rosbridge` hang saat memanggil `/trigger_route`** | `trigger_route_service.py` bersifat *blocking* dan dijalankan di thread utama | Tambahkan argumen **`call_services_in_new_thread:=true`** saat meluncurkan `rosbridge_server`, atau gunakan mekanisme async di `follow_route_web_node` |
| **Peta & arah robot terbalik vertikal** | Lupa membalik sumbu Y (ROS Y+ atas vs Canvas Y+ bawah) | Gunakan rumus `worldToPixel()` / `pixelToWorld()` di Bagian 7 (`py = height - (wy - oy) / resolution`, `canvasAngle = -yawRad`) |
| **TF `map -> base_footprint` belum aktif** | AMCL belum menerima Initial Pose | Kirim `/initialpose` (dari web atau *2D Pose Estimate* di RViz2) 1 kali di awal sesi simulasi |
| **Performa Gazebo berat saat demo** | Gazebo + RViz2 + browser berjalan bersamaan di Laptop A | Jalankan `simulation.launch.py use_rviz:=false` dan buka visualisasi utama dari Web di Laptop B |
