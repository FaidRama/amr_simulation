# Deliver Going: Delivery Autonomous Mobile Robot (AMR)

[![ROS 2 Foxy](https://img.shields.io/badge/ROS_2-Foxy_Fitzroy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/foxy/)
[![Ubuntu 20.04](https://img.shields.io/badge/Ubuntu-20.04_LTS-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/20.04/)
[![Python 3](https://img.shields.io/badge/Python-3.8+-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Arduino Uno](https://img.shields.io/badge/Firmware-Arduino_Uno-00979D?logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![Nav2](https://img.shields.io/badge/Navigation-Nav2_A*_DWB-0A66C2)](https://navigation.ros.org/)

**Deliver Going** adalah proyek perangkat lunak robot pengantar barang otonom (*Delivery Autonomous Mobile Robot* / AMR) berbasis **ROS 2 Foxy Fitzroy** yang berjalan di komputer onboard (**NVIDIA Jetson AGX Xavier** / Ubuntu 20.04) dan mikrokontroler **Arduino Uno**.

Sistem ini mengintegrasikan pemetaan ruangan 2D (*SLAM Toolbox*), lokalisasi partikel (*AMCL*), perencanaan jalur global (*NavFn A\**) serta kontrol gerak lokal (*DWB Local Planner*), deteksi manusia berbasis kamera (*YOLO11n + Finite State Machine*), pengaman kecepatan adaptif, suara peringatan via speaker Bluetooth, dan **Web Dashboard (Flask)** untuk kontrol penuh melalui laptop, tablet, maupun ponsel.

---

## Daftar Isi

1. [Arsitektur Sistem](#arsitektur-sistem)
2. [Struktur Direktori Utama](#struktur-direktori-utama)
3. [Prasyarat & Instalasi](#prasyarat--instalasi)
4. [Penjelasan Source Code Utama](#penjelasan-source-code-utama)
5. [Daftar File Launch & Cara Menjalankannya](#daftar-file-launch--cara-menjalankannya)
6. [Cara Menjalankan & Mengakses Web Dashboard](#cara-menjalankan--mengakses-web-dashboard)
7. [Topik ROS 2 & Pohon Transformasi (TF2)](#topik-ros-2--pohon-transformasi-tf2)

---

## Arsitektur Sistem

Aliran data antar-node dari sensor fisik hingga penggerak motor dan antarmuka Web Dashboard berjalan sebagai berikut:

```mermaid
flowchart LR
    LIDAR["RPLiDAR A1M8 (/dev/rplidar)"] --> RB["rplidar_bridge.py (/scan)"]
    RB --> LF["laser_filter_node.py (/scan_filtered)"]
    LF --> SLAM["slam_toolbox (Mode Mapping)"]
    LF --> NAV["Nav2 Stack: AMCL + Costmap + A* + DWB"]

    CAM["Kamera USB"] --> CP["camera_publisher.py (/camera/image_raw/compressed)"]
    CP --> HA["human_awareness_node.py + fsm.py (YOLO11n)"]
    HA -->|"/human_state"| AVN["adaptive_velocity_node.py (Bootstrap TF & Filter Kecepatan)"]
    HA -->|"/human_state"| VOICE["test_robot_voice.py (Bluetooth TTS)"]

    NAV -->|"/cmd_vel"| AVN
    AVN -->|"/cmd_vel_safe"| AB["arduino_bridge.py (/dev/arduino)"]
    AB <-->|"Serial 115200 baud"| ARD["Arduino Uno (amr_firmware.ino: PI-PSO & Encoder)"]
    AB -->|"/odom & TF odom->base_link"| NAV

    DASH["Web Dashboard: app.py (Flask Port 5000)"] <-->|"Tasks & Status"| WM["waypoint_manager.py"]
    WM -->|"Action NavigateToPose"| NAV
    DASH -->|"Kontrol Mapping, Navigasi & Teleop"| AVN
```

---

## Struktur Direktori Utama

Workspace ROS 2 terdiri atas tiga paket utama di dalam folder `src/`:

```text
Deliver_Going/
├── README.md
└── src/
    ├── Delivery_AMR_description/          # Model 3D robot (URDF/Xacro & Mesh)
    │   ├── config/
    │   │   └── display.rviz
    │   ├── launch/
    │   │   ├── display.launch.py          # Pratinjau URDF + joint GUI di RViz2
    │   │   └── gazebo.launch.py           # Spawn model robot di Gazebo
    │   ├── meshes/                        # File geometri .stl sasis, roda, lidar, kamera
    │   └── urdf/
    │       ├── Delivery_AMR.xacro         # Deskripsi utama geometri & link robot
    │       ├── Delivery_AMR.gazebo        # Plugin sensor & differential drive Gazebo
    │       ├── Delivery_AMR.trans         # Transmisi sendi roda
    │       └── materials.xacro            # Definisi warna/material
    │
    ├── amr_simulation/                    # Paket inti navigasi, sensor, AI, & firmware
    │   ├── arduino/
    │   │   └── amr_firmware/
    │   │       └── amr_firmware.ino       # Firmware Arduino Uno (PI-PSO & encoder)
    │   ├── config/
    │   │   ├── nav2_params.yaml           # Parameter AMCL, Costmap, NavFn A*, & DWB
    │   │   ├── mapper_params_online_async.yaml  # Konfigurasi SLAM Toolbox
    │   │   ├── navigate_w_replanning_and_recovery.xml  # Behavior Tree (0.5 Hz)
    │   │   ├── laser_filter_config.yaml   # Filter kotak laser untuk simulasi
    │   │   ├── cyclonedds_jetson.xml      # Profil CycloneDDS (Jetson / Tailscale)
    │   │   └── cyclonedds_laptop.xml      # Profil CycloneDDS (Laptop operator)
    │   ├── launch/
    │   │   ├── real_mapping.launch.py     # Launch pemetaan pada robot fisik
    │   │   ├── real_navigation.launch.py  # Launch navigasi otonom pada robot fisik
    │   │   ├── bringup.launch.py          # Launch gabungan simulasi Gazebo
    │   │   ├── gazebo.launch.py           # Simulasi dunia + robot di Gazebo
    │   │   ├── slam.launch.py             # SLAM untuk mode simulasi
    │   │   ├── navigation.launch.py       # Nav2 untuk mode simulasi
    │   │   ├── rplidar.launch.py          # Launch mandiri driver RPLiDAR + filter
    │   │   ├── view_map.launch.py         # Buka file peta .yaml/.pgm di RViz2
    │   │   └── view_robot.launch.py       # Visualisasi robot fisik di RViz2
    │   ├── maps/                          # Peta ruangan hasil SLAM (.pgm & .yaml)
    │   ├── rviz/                          # Profil tampilan RViz2 (slam_config.rviz)
    │   ├── worlds/                        # File dunia simulasi Gazebo (.world)
    │   └── scripts/                       # Node Python inti ROS 2
    │       ├── rplidar_bridge.py
    │       ├── laser_filter_node.py
    │       ├── arduino_bridge.py
    │       ├── adaptive_velocity_node.py
    │       ├── camera_publisher.py
    │       ├── human_awareness_node.py
    │       ├── fsm.py
    │       ├── test_robot_voice.py
    │       └── emergency_save_map.py
    │
    └── amr_dashboard/                     # Paket Web Dashboard & pengelola misi
        ├── amr_dashboard/
        │   ├── app.py                     # Server Flask + ROS 2 node terintegrasi
        │   └── waypoint_manager.py        # Eksekutor misi multi-waypoint Nav2
        ├── config/
        │   └── waypoints.yaml             # Simpanan titik lokasi, home, & pengaturan
        ├── launch/
        │   └── dashboard.launch.py        # Launch Web Dashboard + Waypoint + Voice
        ├── static/
        │   ├── css/style.css
        │   └── js/
        │       ├── app.js
        │       ├── map.js
        │       ├── joystick.js
        │       ├── monitoring.js
        │       └── icons.js
        └── templates/
            └── index.html                 # Antarmuka Web Studio Dashboard
```

---

## Prasyarat & Instalasi

### 1. Kebutuhan Sistem
- **OS & ROS 2:** Ubuntu 20.04 LTS dengan **ROS 2 Foxy Fitzroy**
- **Paket ROS 2:**
  ```bash
  sudo apt update && sudo apt install -y \
    ros-foxy-navigation2 \
    ros-foxy-nav2-bringup \
    ros-foxy-slam-toolbox \
    ros-foxy-rplidar-ros \
    ros-foxy-laser-filters \
    ros-foxy-xacro \
    ros-foxy-joint-state-publisher \
    ros-foxy-cv-bridge \
    python3-colcon-common-extensions
  ```
- **Dependensi Python 3:**
  ```bash
  pip3 install flask pyserial pyyaml numpy pillow opencv-python
  ```
  *(Opsional, jika mengaktifkan modul deteksi manusia berbasis kamera: `pip3 install ultralytics` dengan bobot model `yolo11n-pose.pt` atau `yolo11n.pt`.)*

### 2. Clone & Build Workspace
```bash
git clone https://github.com/FaidRama/Deliver_Going.git
cd Deliver_Going

source /opt/ros/foxy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 3. Izin Port Serial Perangkat Keras (Robot Fisik)
Pastikan user Linux memiliki akses ke port USB serial untuk Arduino dan RPLiDAR:
```bash
sudo usermod -aG dialout $USER
# Atau sementara per sesi:
sudo chmod 666 /dev/ttyUSB0 /dev/ttyACM0
```
*(Disarankan membuat aturan `udev` agar port selalu terpasang sebagai `/dev/rplidar` dan `/dev/arduino`.)*

---

## Penjelasan Source Code Utama

### 1. Node Inti (`src/amr_simulation/scripts/`)

| File | Node / Peran | Cara Kerja & Topik Utama |
| :--- | :--- | :--- |
| **`rplidar_bridge.py`** | Driver & Watchdog RPLiDAR | Memastikan hanya ada satu proses LiDAR aktif, memantau port `/dev/rplidar` (fallback `/dev/ttyUSB0`, `115200` baud), melakukan *auto-reset* USB/serial jika pindaian macet, dan menjalankan `rplidar_composition` untuk menerbitkan topik `/scan`. |
| **`laser_filter_node.py`** | Filter Pantulan Sasis | Membuang titik pantulan dari 4 tiang sasis robot memakai tapis kotak persegi (`x: -0.22..0.26 m`, `y: -0.26..0.26 m`), kompensasi rotasi pemasangan `3.14159 rad`, serta rentang `0.05-12.0 m`. Input `/scan` diubah menjadi data bersih pada topik **`/scan_filtered`**. |
| **`arduino_bridge.py`** | Jembatan Serial Arduino | Terhubung ke `/dev/arduino` (`115200` baud). Menerima `/cmd_vel` (atau `/cmd_vel_safe` saat navigasi), mengirim perintah `"V,<v>,<w>\n"` ke Arduino dengan *watchdog* `20 Hz`, membaca stream pulsa `"ENC:<left>,<right>"`, serta menghitung dan menerbitkan **`/odom`** + TF **`odom -> base_link`** pada `50 Hz`. Dilengkapi fitur *auto-reconnect* USB. |
| **`adaptive_velocity_node.py`** | Pengaman Kecepatan & Bootstrap TF | Memiliki dua tugas utama: (1) membatasi kecepatan `/cmd_vel` menjadi `/cmd_vel_safe` secara adaptif berdasarkan `/human_state` (`NORMAL`: `0.45 m/s`, `REDUCED_SPEED`: `0.20 m/s`, `SAFE_STOP`: `0 m/s`, plus *bypass* otomatis bila menunggu lama), dan (2) menjaga ketersediaan TF `map -> odom` sejak `t = 0s` serta menjalankan kalibrasi putar awal (*auto-alignment* AMCL). |
| **`camera_publisher.py`** | Streaming Kamera Latensi Rendah | Menggunakan *threaded reader* untuk terus menguras kernel buffer V4L2 agar frame selalu real-time, lalu mengompresi gambar ke `480x270 @ 20 FPS` (JPEG quality `55`) pada topik **`/camera/image_raw/compressed`**. |
| **`human_awareness_node.py`** | Deteksi Manusia (Vision AI) | Memproses frame kamera dengan **YOLO11n**, mengekstrak fitur *bounding box* untuk estimasi jarak, mengklasifikasikan zona kedekatan, lalu meneruskan ke modul FSM untuk menerbitkan **`/human_state`**, **`/human_info`** (JSON), dan **`/camera/image_annotated/compressed`**. |
| **`fsm.py`** | *Finite State Machine* Keselamatan | Pustaka state machine yang dipakai `human_awareness_node.py`. Mengelola zona (`NONE`, `FAR`, `MEDIUM`, `NEAR`) menjadi status (`NORMAL`, `REDUCED_SPEED`, `SAFE_STOP`) menggunakan *hysteresis*, toleransi deteksi berkedip (*miss tolerance*), dan *debounce* saat kembali ke status lebih longgar. |
| **`test_robot_voice.py`** | Node Suara & Watchdog Bluetooth | Dijalankan dengan flag `--node`. Menyediakan antrean audio non-blocking untuk perintah suara (`/robot_voice/say` dan `/robot_voice/play`), otomatis mengucapkan peringatan jika status `SAFE_STOP` bertahan melebihi ambang waktu, dan menjaga koneksi speaker Bluetooth lewat `bluetoothctl` watchdog. |
| **`emergency_save_map.py`** | Penyimpan Peta Cepat | Skrip utilitas untuk langsung menyimpan isi topik `/map` ke file `.pgm` dan `.yaml` menggunakan QoS *Transient Local* agar terhindar dari galat *timeout*. |

### 2. Firmware Mikrokontroler (`src/amr_simulation/arduino/amr_firmware/amr_firmware.ino`)

Firmware untuk **Arduino Uno** yang mengendalikan sistem penggerak *differential drive* dengan driver motor **BTS7960** dan motor **DC PG36** ber-enkoder *Hall Effect*:
- **Kinematika & Serial Parser:** Menerima perintah kecepatan linear dan angular (`V,<v>,<w>` maupun `CMD,<v>,<w>`) pada `115200` baud lalu mengubahnya menjadi target RPM roda kiri dan kanan (`wheel_diameter = 0.125 m`, `wheel_separation = 0.458 m`).
- **Kendali Kecepatan PI (50 Hz):** Menghitung error kecepatan roda setiap `20 ms` dengan dual mode gain (default **PI-PSO** dan cadangan *Trial-Error*) untuk menjaga putaran roda stabil meski ada perubahan beban.
- **Umpan Balik Odometri:** Mengirim pembacaan delta/total pulsa enkoder kembali ke `arduino_bridge.py` melalui protokol serial.

### 3. Paket Web Dashboard (`src/amr_dashboard/`)

| File | Peran | Penjelasan Teknis |
| :--- | :--- | :--- |
| **`amr_dashboard/app.py`** | Backend Flask + ROS 2 | Menjalankan server HTTP Flask (`0.0.0.0:5000`, `threaded=True`) bersama node ROS 2 dalam satu proses. Mengelola subproses *mapping*, *navigation*, *arduino*, *camera*, dan *human awareness*, menyimpan peta & riwayat misi ke SQLite (`amr_dashboard.db`), serta menyediakan 50+ endpoint REST API (`/api/status`, `/api/map`, `/api/delivery/start`, `/api/cmd_vel`, `/api/initialpose`, `/api/relocalize/start`, `/api/bluetooth/*`, dll.). |
| **`amr_dashboard/waypoint_manager.py`** | Pengelola Misi Pengantaran | Node ROS 2 yang menerima daftar tugas (*pickup* dan *delivery*), lalu mengeksekusi aksi Nav2 `NavigateToPose` secara berurutan menggunakan sinkronisasi `threading.Event` (aman terhadap deadlock *executor* ROS 2 Foxy), lengkap dengan alur konfirmasi operator (*Barang Sudah Dimuat / Diambil*) dan fitur *Return to Home*. |
| **`templates/index.html` & `static/js/*`** | Frontend Control Studio | Antarmuka web responsif (*Overview*, *Cockpit*, *Delivery*, dan *Settings*) dengan kanvas peta interaktif (`map.js`), joystick virtual (`joystick.js`), grafik & log status real-time (`monitoring.js`), dan kontrol penuh perangkat keras (`app.js`). |

### 4. Konfigurasi Penting (`src/amr_simulation/config/` & `src/amr_dashboard/config/`)

| File Konfigurasi | Fungsi |
| :--- | :--- |
| **`nav2_params.yaml`** | Parameter operasional Nav2: konfigurasi `amcl` (`300-2000` partikel, `update_min_d: 0.03 m`, `update_min_a: 0.04 rad`), `global_costmap` & `local_costmap` (`robot_radius: 0.30 m`, `inflation_radius: 0.52 m`, `cost_scaling_factor: 3.0`), `planner_server` (`NavFnPlanner` dengan `use_astar: true`), serta `controller_server` (`DWBLocalPlanner` dengan *critics* `RotateToGoal`, `Oscillation`, `BaseObstacle`, `PathAlign`, `PathDist`, `GoalDist`). |
| **`mapper_params_online_async.yaml`** | Konfigurasi `slam_toolbox`: solver `CeresSolver`, resolusi peta `0.05 m/piksel`, jarak laser maksimum `12.0 m`, ambang gerak minimal (`0.15 m` / `0.2 rad`), dan aktivasi *loop closure*. |
| **`navigate_w_replanning_and_recovery.xml`** | Definisi *Behavior Tree* Nav2 yang memicu pembaruan jalur global secara periodik pada **`0.5 Hz`** (`2000 ms`) serta menyetel `server_timeout="2000"` untuk mencegah batas waktu premature pada `bt_navigator` ROS 2 Foxy. |
| **`waypoints.yaml`** | Penyimpanan koordinat *home position*, daftar titik *pickup/delivery* per peta, serta preferensi kecepatan dan tema dashboard. |
| **`cyclonedds_jetson.xml` / `cyclonedds_laptop.xml`** | Pengaturan DDS jaringan untuk komunikasi ROS 2 multi-mesin antara Jetson dan laptop operator (mendukung antarmuka mesh VPN Tailscale). |

---

## Daftar File Launch & Cara Menjalankannya

Sebelum menjalankan perintah apa pun, pastikan environment workspace sudah aktif:
```bash
source /opt/ros/foxy/setup.bash
source ~/Deliver_Going/install/setup.bash
```

### Ringkasan Seluruh Launch File Utama

| Paket | File Launch | Target | Fungsi Utama |
| :--- | :--- | :--- | :--- |
| `amr_simulation` | `real_mapping.launch.py` | Robot Fisik | Menyalakan RPLiDAR, filter sasis, Arduino bridge, TF2, dan `slam_toolbox` untuk membuat peta baru. |
| `amr_simulation` | `real_navigation.launch.py` | Robot Fisik | Menyalakan seluruh sensor, filter, `adaptive_velocity_node`, dan stack penuh Nav2 (`map_server`, `amcl`, `planner`, `controller`, `bt_navigator`, dll.). |
| `amr_dashboard` | `dashboard.launch.py` | Robot Fisik / Server | Menjalankan `waypoint_manager`, `robot_voice_node`, dan server Flask `dashboard_server` (port `5000`). |
| `amr_simulation` | `bringup.launch.py` | Simulasi Gazebo | Menjalankan simulasi penuh (Gazebo + opsional SLAM / Nav2 / Human Awareness). |
| `amr_simulation` | `gazebo.launch.py` | Simulasi Gazebo | Memuat dunia `peta_dc.world` dan spawn model URDF `Delivery_AMR`. |
| `amr_simulation` | `slam.launch.py` | Simulasi Gazebo | Menjalankan filter laser, `slam_toolbox`, dan RViz2 untuk pemetaan simulasi. |
| `amr_simulation` | `navigation.launch.py` | Simulasi Gazebo | Menjalankan Nav2 `bringup_launch.py` dan RViz2 pada mode simulasi (`use_sim_time:=true`). |
| `amr_simulation` | `rplidar.launch.py` | Utilitas Sensor | Menguji driver `rplidar_composition` dan `laser_filter_node.py` secara terpisah. |
| `amr_simulation` | `view_map.launch.py` | Utilitas Visual | Membuka file peta `.yaml`/`.pgm` menggunakan `map_server` dan RViz2. |
| `amr_simulation` | `view_robot.launch.py` | Utilitas Visual | Menampilkan model URDF robot fisik di RViz2 dari laptop tanpa membebani Jetson. |
| `Delivery_AMR_description` | `display.launch.py` | Utilitas URDF | Membuka model robot di RViz2 beserta `joint_state_publisher_gui`. |

---

### 1. Pemetaan Ruangan pada Robot Fisik (`real_mapping.launch.py`)
Menjalankan `rplidar_bridge`, `laser_filter`, `arduino_bridge`, static TF, dan `async_slam_toolbox_node` (otomatis membersihkan proses ROS 2 lama sebelum mulai).

```bash
ros2 launch amr_simulation real_mapping.launch.py
```
**Argumen yang tersedia:**
- `use_arduino:=True|False` (default: `True`): gunakan odometri & motor Arduino.
- `camera:=True|False` (default: `False`): nyalakan `camera_publisher.py`.
- `rviz:=True|False` (default: `False`): buka RViz2 langsung.

**Menyimpan peta hasil mapping ke `src/amr_simulation/maps/`:**
```bash
ros2 run amr_simulation emergency_save_map.py nama_peta_baru
```
*(Atau cukup klik tombol **Save Map** langsung dari antarmuka Web Dashboard.)*

### 2. Navigasi Otonom pada Robot Fisik (`real_navigation.launch.py`)
Menjalankan stack navigasi lengkap yang dikelola satu `lifecycle_manager_navigation` secara berurutan (mencegah *race condition* costmap pada ROS 2 Foxy) serta `adaptive_velocity_node`.

```bash
ros2 launch amr_simulation real_navigation.launch.py \
  map:=/path/ke/Deliver_Going/src/amr_simulation/maps/peta_l1_dc.yaml
```
**Argumen yang tersedia:**
- `map:=<path_yaml>`: lokasi file `.yaml` peta yang dipakai.
- `params_file:=<path_yaml>`: default ke `src/amr_simulation/config/nav2_params.yaml`.
- `use_sim_time:=False|True` (default: `False`).
- `autostart:=True|False` (default: `True`).
- `use_arduino:=True|False` (default: `True`).
- `rviz:=False|True` (default: `False`).

### 3. Menjalankan Simulasi Gazebo (`bringup.launch.py`)
```bash
# Simulasi dengan Nav2 dan Human Awareness aktif (default)
ros2 launch amr_simulation bringup.launch.py

# Simulasi mode pemetaan SLAM (matikan Nav2)
ros2 launch amr_simulation bringup.launch.py slam:=True nav:=False human:=False
```

---

## Cara Menjalankan & Mengakses Web Dashboard

Untuk operasional harian di robot fisik, cukup jalankan **Web Dashboard** karena seluruh mode (*Mapping*, *Navigation*, *Kamera*, dan *Human Awareness*) sudah bisa dinyalakan dan dimatikan langsung dari tombol di halaman web.

### 1. Menyalakan Server Dashboard
```bash
source /opt/ros/foxy/setup.bash
source ~/Deliver_Going/install/setup.bash
ros2 launch amr_dashboard dashboard.launch.py
```
Perintah ini menjalankan tiga node secara bersamaan:
1. `waypoint_manager`: pengelola antrean misi pengantaran.
2. `robot_voice_node` (`test_robot_voice.py --node`): TTS & penjaga koneksi speaker Bluetooth.
3. `dashboard_server`: server Flask pada **`0.0.0.0:5000`**.

### 2. Membuka Antarmuka Dashboard di Browser
Setelah `dashboard_server` berjalan, buka browser (Chrome / Edge / Firefox / Safari) sesuai posisi perangkatmu:

- **Langsung di layar / komputer onboard robot:**
  ```text
  http://localhost:5000
  ```
- **Dari Laptop, Tablet, atau HP dalam jaringan Wi-Fi yang sama:**
  Cek terlebih dahulu alamat IP onboard komputer robot dengan perintah `hostname -I`, lalu buka:
  ```text
  http://<IP_ROBOT>:5000
  # Contoh: http://192.168.1.50:5000
  ```
- **Akses jarak jauh melalui Tailscale VPN:**
  ```text
  http://<IP_TAILSCALE_ROBOT>:5000
  ```

### 3. Fitur Utama di Web Dashboard
- **Control Mapping & Navigation:** Pilih peta `.yaml` aktif, mulai/hentikan mode SLAM atau Navigasi Otonom, serta simpan peta baru tanpa perlu SSH manual ke terminal.
- **Initial Pose & Auto-Relocalize 360°:** Klik posisi awal robot langsung di peta atau jalankan kalibrasi putar otomatis agar partikel AMCL cepat konvergen.
- **Manajemen Waypoint & Dispatch Pengantaran:** Tambah titik *Pickup* dan *Delivery*, kirim misi pengantaran multi-titik, konfirmasi pemuatan/pengambilan barang, serta tombol *Return to Home*.
- **Teleop Virtual Joystick:** Kendalikan gerakan robot secara manual melalui sentuhan layar atau keyboard.
- **Live Camera & Human Awareness:** Nyalakan streaming kamera USB, lihat visualisasi deteksi YOLO11n, dan pantau status `NORMAL` / `REDUCED_SPEED` / `SAFE_STOP`.
- **Voice, Bluetooth & System Monitor:** Tes ucapan TTS, sambungkan speaker Bluetooth, pantau penggunaan CPU/RAM/suhu Jetson, hingga tombol *Reboot* / *Poweroff*.

---

## Topik ROS 2 & Pohon Transformasi (TF2)

### Rantai Transformasi Koordinat (TF2)
```text
map  ──(slam_toolbox / nav2_amcl)──>  odom  ──(arduino_bridge.py @ 50 Hz)──>  base_link
                                                                               ├──> laser (static TF, yaw 3.14159 rad)
                                                                               └──> base_footprint (static TF)
```

### Daftar Topik ROS 2 Utama

| Topik | Tipe Pesan | Penerbit -> Pelanggan | Fungsi |
| :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | `rplidar_bridge` -> `laser_filter` | Pindaian LiDAR 2D mentah. |
| `/scan_filtered` | `sensor_msgs/LaserScan` | `laser_filter` -> `slam_toolbox` / `Nav2` | Pindaian bersih bebas pantulan tiang sasis. |
| `/odom` | `nav_msgs/Odometry` | `arduino_bridge` -> `Nav2` / `adaptive_velocity` | Estimasi posisi & kecepatan dari enkoder roda. |
| `/map` | `nav_msgs/OccupancyGrid` | `slam_toolbox` / `map_server` -> `Nav2` / `Dashboard` | Peta grid okupansi 2D ruangan. |
| `/plan` | `nav_msgs/Path` | `planner_server (A*)` -> `controller_server` / `Dashboard` | Lintasan rute global bebas tabrakan. |
| `/cmd_vel` | `geometry_msgs/Twist` | `controller_server (DWB)` / `Dashboard` -> `adaptive_velocity` | Perintah kecepatan mentah. |
| `/cmd_vel_safe` | `geometry_msgs/Twist` | `adaptive_velocity` -> `arduino_bridge` | Perintah kecepatan aman setelah filter *human-aware*. |
| `/human_state` | `std_msgs/String` | `human_awareness_node` -> `adaptive_velocity` / `voice` | Status keselamatan (`NORMAL`, `REDUCED_SPEED`, `SAFE_STOP`). |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | `camera_publisher` -> `human_awareness` / `Dashboard` | Stream video kamera terkompresi. |
| `/robot_voice/say` | `std_msgs/String` | `Dashboard` / `waypoint_manager` -> `robot_voice_node` | Antrean teks untuk diucapkan melalui TTS speaker. |
