#!/usr/bin/env python3
"""
=================================================================
AMR DELIVERY DASHBOARD - Flask Server + ROS2 Integration
Server utama yang berjalan di Jetson Nano.
Menggabungkan Flask HTTP server dengan ROS2 node dalam satu proses.
=================================================================
"""
import os
import sys
import pwd
import shutil
import json
import copy
import time
import math
import sqlite3
import threading
import signal
import subprocess
import re
import hashlib
import urllib.request
import urllib.parse
from datetime import datetime
from io import BytesIO

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String, Bool
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np

try:
    from std_srvs.srv import Empty
    HAS_STD_SRVS = True
except ImportError:
    HAS_STD_SRVS = False

try:
    from tf2_ros import Buffer, TransformListener
    HAS_TF2 = True
except ImportError:
    HAS_TF2 = False
    print('[WARN] tf2_ros tidak tersedia. Menggunakan fallback /amcl_pose.')

from flask import Flask, render_template, jsonify, request, Response, send_file

# Coba import cv_bridge & cv2 (untuk camera streaming)
try:
    # pyrefly: ignore [missing-import]
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

try:
    from cv_bridge import CvBridge
    HAS_CV_BRIDGE = True
except ImportError:
    HAS_CV_BRIDGE = False

HAS_CAMERA = HAS_CV2 or HAS_CV_BRIDGE
if not HAS_CAMERA:
    print('[WARN] OpenCV atau cv_bridge tidak tersedia. Camera streaming dinonaktifkan.')

try:
    from PIL import Image as PILImage
    HAS_PIL = True
except ImportError:
    HAS_PIL = False
    print('[WARN] Pillow tidak tersedia. Map rendering terbatas.')

import yaml


# =====================================================================
# KONFIGURASI
# =====================================================================
# Cari path berdasarkan environment (dev vs installed)
def find_package_path():
    """Cari root directory package, baik saat development atau installed."""
    # Cek apakah dijalankan dari source (development)
    src_path = os.path.join(os.path.dirname(__file__), '..')
    if os.path.exists(os.path.join(src_path, 'templates')):
        return os.path.abspath(src_path)
    
    # Cek installed path via ament
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('amr_dashboard')
    except Exception:
        pass
    
    return os.path.abspath(src_path)


PKG_PATH = find_package_path()
TEMPLATE_DIR = os.path.join(PKG_PATH, 'templates')
STATIC_DIR = os.path.join(PKG_PATH, 'static')
AUDIO_CACHE_DIR = os.path.join(STATIC_DIR, 'audio_cache')
os.makedirs(AUDIO_CACHE_DIR, exist_ok=True)

# Cari path peta dari package amr_simulation
MAP_PGM_PATH = None
MAP_YAML_PATH = None
MAP_METADATA = {}
ACTIVE_MAP_FILE = 'peta_1b.yaml'


def get_workspace_roots():
    """Dapatkan daftar kemungkinan root workspace (Jetson ~/deliver_amr & Laptop ~/Documents/amr_ws)."""
    roots = []
    env_ws = os.environ.get('AMR_WS')
    if env_ws:
        roots.append(os.path.expanduser(env_ws))
    curr = os.path.abspath(os.path.dirname(__file__))
    for _ in range(6):
        if os.path.isdir(os.path.join(curr, 'src')):
            if curr not in roots:
                roots.append(curr)
            break
        curr = os.path.dirname(curr)
    for candidate in ('~/deliver_amr', '~/Documents/amr_ws'):
        exp = os.path.expanduser(candidate)
        if os.path.isdir(exp) and exp not in roots:
            roots.append(exp)
    if not roots:
        roots.append(os.path.expanduser('~/Documents/amr_ws'))
    return roots


def get_ros_launch_prefix():
    """Menghasilkan baris setup environment ROS (Domain ID, RMW CycloneDDS, source workspace)."""
    ws_roots = get_workspace_roots()
    domain_id = os.environ.get('ROS_DOMAIN_ID', '0')
    localhost_only = os.environ.get('ROS_LOCALHOST_ONLY', '0')
    rmw = os.environ.get('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    cdds_uri = os.environ.get('CYCLONEDDS_URI', '')

    parts = [
        f'export ROS_DOMAIN_ID={domain_id}',
        f'export ROS_LOCALHOST_ONLY={localhost_only}',
        f'export RMW_IMPLEMENTATION={rmw}',
    ]
    if cdds_uri:
        parts.append(f'export CYCLONEDDS_URI="{cdds_uri}"')
    else:
        for wr in ws_roots:
            cand = os.path.join(wr, 'src', 'amr_simulation', 'config', 'cyclonedds_jetson.xml')
            if os.path.exists(cand):
                parts.append(f'export CYCLONEDDS_URI="file://{cand}"')
                break

    parts.append('source /opt/ros/foxy/setup.bash 2>/dev/null || true')
    for wr in reversed(ws_roots):
        setup_bash = os.path.join(wr, 'install', 'setup.bash')
        if os.path.exists(setup_bash):
            parts.append(f'source "{setup_bash}"')
    return parts


def get_maps_directories():
    """Dapatkan daftar direktori maps/ dari source workspace dan installed share."""
    dirs = []
    for ws_root in get_workspace_roots():
        src_maps = os.path.join(ws_root, 'src', 'amr_simulation', 'maps')
        if os.path.isdir(src_maps) and src_maps not in dirs:
            dirs.append(src_maps)
    try:
        from ament_index_python.packages import get_package_share_directory
        sim_maps = os.path.join(get_package_share_directory('amr_simulation'), 'maps')
        if os.path.isdir(sim_maps) and sim_maps not in dirs:
            dirs.append(sim_maps)
    except Exception:
        pass
    return dirs


CONFIG_LOCK = threading.RLock()
waypoints_config = {}


def _normalize_map_key(map_name):
    """Normalisasi nama file peta menjadi key konsisten (mis. 'peta_1b.yaml' atau 'live')."""
    if not map_name:
        return ''
    raw = str(map_name).strip()
    if not raw:
        return ''
    clean = raw.split(' ')[0].split('(')[0].strip()
    if not clean:
        return ''
    if clean == 'live':
        return 'live'
    clean = os.path.basename(clean)
    if not clean.endswith('.yaml'):
        clean += '.yaml'
    return clean


def _disk_map_filenames():
    """Kumpulkan seluruh nama file peta .yaml yang benar-benar ada di direktori maps/."""
    names = set()
    for d in get_maps_directories():
        try:
            for fname in os.listdir(d):
                if fname.endswith('.yaml'):
                    names.add(fname)
        except Exception:
            pass
    return names


def list_available_maps():
    """Kembalikan daftar file peta (.yaml) yang tersedia + opsi live ROS2 /map beserta jumlah titik."""
    found = {}
    labels = {
        'peta_l1_ddc.yaml': 'peta_l1_ddc.yaml (Peta Lantai 1 DDC)',
        'peta_1b.yaml': 'peta_1b.yaml (Real Navigation Default)',
        'peta_kampus.yaml': 'peta_kampus.yaml (Peta Kampus)',
        'peta_rumah.yaml': 'peta_rumah.yaml (Peta Rumah)',
    }
    with CONFIG_LOCK:
        map_configs = waypoints_config.get('map_configs', {}) if isinstance(waypoints_config, dict) else {}
        for d in get_maps_directories():
            try:
                for fname in sorted(os.listdir(d)):
                    if fname.endswith('.yaml') and fname not in found:
                        mc = map_configs.get(fname, {})
                        pts = mc.get('predefined_points', []) if isinstance(mc, dict) else []
                        found[fname] = {
                            'id': fname,
                            'name': labels.get(fname, fname),
                            'type': 'real',
                            'points_count': len(pts),
                            'deletable': True,
                        }
            except Exception:
                pass
        res = list(found.values())
        live_mc = map_configs.get('live', {})
        live_pts = live_mc.get('predefined_points', []) if isinstance(live_mc, dict) else []
        res.append({
            'id': 'live',
            'name': 'Live ROS2 /map Topic (SLAM Real-Time / Map Server)',
            'type': 'live',
            'points_count': len(live_pts),
            'deletable': False,
        })
    return res


def find_map_files(map_yaml_name=None):
    """Cari dan muat file peta dari amr_simulation package sesuai nama peta aktif."""
    global MAP_PGM_PATH, MAP_YAML_PATH, MAP_METADATA, ACTIVE_MAP_FILE

    if map_yaml_name:
        clean = _normalize_map_key(map_yaml_name)
        if clean:
            ACTIVE_MAP_FILE = clean

    if ACTIVE_MAP_FILE == 'live':
        print('[MAP] Mode peta diset ke LIVE ROS2 /map topic')
        if MAP_PGM_PATH and os.path.exists(MAP_PGM_PATH):
            return
        target_yaml = 'peta_1b.yaml'
    else:
        target_yaml = ACTIVE_MAP_FILE or 'peta_1b.yaml'

    yaml_candidate = None
    for d in get_maps_directories():
        cand = os.path.join(d, target_yaml)
        if os.path.exists(cand):
            yaml_candidate = cand
            break

    if not yaml_candidate:
        print(f'[WARN] File peta "{target_yaml}" tidak ditemukan, mencari fallback...')
        for d in get_maps_directories():
            for fallback in ('peta_1b.yaml', 'peta_l1_ddc.yaml', 'digital_center_l1.yaml'):
                cand = os.path.join(d, fallback)
                if os.path.exists(cand):
                    yaml_candidate = cand
                    break
            if yaml_candidate:
                break
        if not yaml_candidate:
            for d in get_maps_directories():
                try:
                    for fname in sorted(os.listdir(d)):
                        if fname.endswith('.yaml'):
                            yaml_candidate = os.path.join(d, fname)
                            break
                except Exception:
                    pass
                if yaml_candidate:
                    break

    if yaml_candidate and os.path.exists(yaml_candidate):
        MAP_YAML_PATH = yaml_candidate
        if ACTIVE_MAP_FILE != 'live':
            ACTIVE_MAP_FILE = os.path.basename(yaml_candidate)
        with open(MAP_YAML_PATH, 'r') as f:
            MAP_METADATA = yaml.safe_load(f) or {}

        img_field = MAP_METADATA.get('image', os.path.basename(yaml_candidate).replace('.yaml', '.pgm'))
        map_dir = os.path.dirname(MAP_YAML_PATH)
        cand_pgm = os.path.join(map_dir, img_field)
        if not os.path.exists(cand_pgm):
            cand_pgm = os.path.join(map_dir, os.path.basename(img_field))
        MAP_PGM_PATH = cand_pgm
        print(f'[MAP] Loaded ({ACTIVE_MAP_FILE}): {MAP_PGM_PATH}')
        print(f'[MAP] Resolution: {MAP_METADATA.get("resolution", 0.05)} m/px | Origin: {MAP_METADATA.get("origin", [0, 0, 0])}')
    else:
        MAP_YAML_PATH = None
        MAP_PGM_PATH = None
        MAP_METADATA = {}
        ACTIVE_MAP_FILE = 'live'
        print('[WARN] Tidak ada file peta .yaml di direktori maps/; fallback ke LIVE /map.')


# =====================================================================
# DATABASE (SQLite untuk riwayat delivery)
# =====================================================================
DB_PATH = os.path.join(os.path.expanduser('~'), '.amr_dashboard', 'history.db')

def init_database():
    """Inisialisasi database SQLite."""
    os.makedirs(os.path.dirname(DB_PATH), exist_ok=True)
    conn = sqlite3.connect(DB_PATH)
    c = conn.cursor()
    c.execute('''CREATE TABLE IF NOT EXISTS delivery_history (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        mission_id TEXT,
        pickup_name TEXT,
        pickup_x REAL,
        pickup_y REAL,
        delivery_name TEXT,
        delivery_x REAL,
        delivery_y REAL,
        status TEXT,
        duration REAL,
        timestamp TEXT
    )''')
    conn.commit()
    conn.close()

def save_to_history(mission_data):
    """Simpan hasil misi ke database."""
    try:
        conn = sqlite3.connect(DB_PATH)
        c = conn.cursor()
        for task in mission_data.get('tasks', []):
            pk = task.get('pickup') or {}
            dl = task.get('delivery') or task.get('destination') or {}
            c.execute('''INSERT INTO delivery_history 
                (mission_id, pickup_name, pickup_x, pickup_y, 
                 delivery_name, delivery_x, delivery_y, 
                 status, duration, timestamp)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)''',
                (
                    mission_data.get('mission_id', ''),
                    pk.get('name', 'Direct / Sekali Antar'),
                    float(pk.get('x', 0.0)),
                    float(pk.get('y', 0.0)),
                    dl.get('name', 'Tujuan'),
                    float(dl.get('x', 0.0)),
                    float(dl.get('y', 0.0)),
                    task.get('status', 'unknown'),
                    mission_data.get('elapsed_time', 0),
                    datetime.now().isoformat()
                ))
        conn.commit()
        conn.close()
    except Exception as e:
        print(f'[DB ERROR] {e}')


# =====================================================================
# ROS2 DASHBOARD NODE
# =====================================================================
class DashboardNode(Node):
    """Node ROS2 yang mengumpulkan semua data untuk dashboard."""
    
    def __init__(self):
        super().__init__('dashboard_server')

        # === DATA STORE (thread-safe, reentrant) ===
        self.lock = threading.RLock()
        self.robot_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.pose_source = 'NONE'  # 'TF_MAP', 'AMCL', 'ODOM', atau 'NONE'
        self.last_amcl_time = 0.0
        self.last_tf_time = 0.0
        self.has_map_pose = False
        self.live_map_png = None
        self.live_map_meta = None
        self.latest_map_msg = None
        self.delivery_status = {'status': 'idle', 'current_phase': 'idle'}
        self.human_status = 'NO_HUMAN'
        self.human_state = None            # nilai dari /human_state (NORMAL, REDUCED_SPEED, SAFE_STOP)
        self.human_info = None            # dict JSON dari /human_info (detail deteksi)
        self.last_human_status_time = 0.0  # waktu terakhir /human_status diterima
        self.last_human_state_time = 0.0   # waktu terakhir /human_state diterima
        self.last_human_info_time = 0.0    # waktu terakhir /human_info diterima
        self.latest_frame = None  # JPEG bytes terakhir dari kamera
        self.cmd_vel_current = {'linear': 0.0, 'angular': 0.0}
        self.odom_speed = {'linear': 0.0, 'angular': 0.0}
        self.arduino_ready = False
        self.last_arduino_ready_time = 0.0
        self.last_odom_time = 0.0
        self.last_status_time = 0.0  # Waktu terakhir status diterima
        self._history_saved_ids = set()  # Track misi yang sudah disimpan ke history
        self.nav_path = []  # List titik jalur navigasi global dari /plan Nav2
        self.last_path_time = 0.0
        self.last_odom_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.odom_to_map_offset = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.amcl_cov = {'sigma_xy': 99.0, 'sigma_yaw': math.pi, 'stamp': 0.0}
        
        # === TF2 LISTENER (Real-time map -> base_link seperti RViz) ===
        if HAS_TF2:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_pose_timer = self.create_timer(0.1, self.update_tf_pose)
        
        # === SUBSCRIBERS ===
        # Status kesiapan hardware Arduino Bridge (/arduino/ready latched)
        ready_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.arduino_ready_sub = self.create_subscription(
            Bool, '/arduino/ready', self.on_arduino_ready, ready_qos)

        # Nav2 Global Planned Path (/plan)
        self.plan_sub = self.create_subscription(
            Path, '/plan', self.on_plan, 10)

        # Posisi AMR dari AMCL (mendukung TRANSIENT_LOCAL latched & VOLATILE)
        amcl_qos_tl = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.pose_sub_tl = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.on_pose, amcl_qos_tl)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose', 
            self.on_pose, QoSProfile(depth=10))
        
        # Live OccupancyGrid dari /map (nav2_map_server / slam_toolbox)
        map_qos_tl = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.map_sub_tl = self.create_subscription(
            OccupancyGrid, '/map', self.on_map_grid, map_qos_tl)
        self.map_sub_vol = self.create_subscription(
            OccupancyGrid, '/map', self.on_map_grid, 1)
        
        # Status delivery dari waypoint_manager
        self.status_sub = self.create_subscription(
            String, '/amr/delivery_status', self.on_delivery_status, 10)
        self.delivery_log_sub = self.create_subscription(
            String, '/amr/delivery_log', self.on_delivery_log, 20)
        
        # Status human awareness (/human_state, /human_status, dan /human_info)
        self.human_sub = self.create_subscription(
            String, '/human_status', self.on_human_status, 10)
        self.human_state_sub = self.create_subscription(
            String, '/human_state', self.on_human_state, 10)
        # Detail deteksi (JSON) untuk keterangan di bawah frame kamera
        self.human_info_sub = self.create_subscription(
            String, '/human_info', self.on_human_info, 10)

        # Monitor kecepatan cmd_vel & odometry
        self.cmd_vel_listen_sub = self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd_vel_listen, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.on_odom, 10)
        
        # === PUBLISHERS ===
        # Task delivery ke waypoint_manager
        self.task_pub = self.create_publisher(String, '/amr/delivery_tasks', 10)
        # Kontrol delivery (cancel, pause, resume, reload_config)
        self.control_pub = self.create_publisher(String, '/amr/delivery_control', 10)
        # Manual velocity
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # Voice & Bluetooth robot speaker
        self.voice_status = {'connected': False, 'target_mac': '', 'target_name': ''}
        self.voice_status_sub = self.create_subscription(
            String, '/robot_voice/status', self.on_voice_status, 10)
        self.voice_say_pub = self.create_publisher(String, '/robot_voice/say', 10)
        self.voice_play_pub = self.create_publisher(String, '/robot_voice/play', 10)
        self.voice_config_pub = self.create_publisher(String, '/robot_voice/config', 10)
        # Initial pose AMCL (/initialpose) - Dukung Transient Local & Volatile QoS
        qos_tl = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', qos_tl)
        self.initialpose_pub_vol = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        
        # Service client untuk AMCL global localization & nomotion scan update
        if HAS_STD_SRVS:
            self.relocalize_client = self.create_client(Empty, '/reinitialize_global_localization')
            self.nomotion_client = self.create_client(Empty, '/request_nomotion_update')
        else:
            self.relocalize_client = None
            self.nomotion_client = None
        
        # === CAMERA SUBSCRIBER ===
        if HAS_CAMERA:
            self.bridge = CvBridge() if HAS_CV_BRIDGE else None
            self.last_cam_time = 0
            self.last_annotated_time = 0
            self.cam_sub = self.create_subscription(
                Image, '/camera/image_raw', self.on_camera, 1)
            self.cam_sub_sensor = self.create_subscription(
                Image, '/camera_sensor/image_raw', self.on_camera, 1)
            # Frame ber-anotasi (bbox/HUD) sengaja TIDAK di-subscribe: dulu stream
            # berpindah-pindah antara frame annotated (~0.8 FPS) dan raw saat annotated
            # telat >1.5 dtk -> kedap-kedip. Hasil deteksi kini lewat /human_info (teks).
            self.cam_sub_comp = self.create_subscription(
                CompressedImage, '/camera/image_raw/compressed', self.on_compressed_camera, 1)
        
        # Timer untuk cek stale status (jika waypoint_manager mati)
        self.stale_timer = self.create_timer(3.0, self.check_stale_status)
        
        self.get_logger().info('Dashboard Server Node AKTIF')
    
    def on_plan(self, msg):
        """Callback jalur navigasi global Nav2 (/plan)."""
        pts = []
        n = len(msg.poses)
        if n > 0:
            step = max(1, n // 100)
            for i in range(0, n, step):
                p = msg.poses[i].pose.position
                pts.append({'x': round(float(p.x), 3), 'y': round(float(p.y), 3)})
            last_p = msg.poses[-1].pose.position
            if not pts or pts[-1]['x'] != round(float(last_p.x), 3) or pts[-1]['y'] != round(float(last_p.y), 3):
                pts.append({'x': round(float(last_p.x), 3), 'y': round(float(last_p.y), 3)})

        with self.lock:
            self.nav_path = pts
            self.last_path_time = time.time()

    def update_tf_pose(self):
        """Ambil posisi robot real-time dari TF tree (map -> base_footprint / base_link) persis seperti RViz."""
        if not HAS_TF2:
            return
        for child_frame in ('base_footprint', 'base_link'):
            try:
                t = self.tf_buffer.lookup_transform(
                    'map', child_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.04)
                )
                tr = t.transform.translation
                q = t.transform.rotation
                siny = 2.0 * (q.w * q.z + q.x * q.y)
                cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                yaw = math.atan2(siny, cosy)
                with self.lock:
                    self.last_tf_time = time.time()
                    self.has_map_pose = True
                    self.pose_source = 'TF_MAP'
                    self.robot_pose = {
                        'x': round(float(tr.x), 3),
                        'y': round(float(tr.y), 3),
                        'yaw': round(float(yaw), 3)
                    }
                    # Update offset odom -> map agar fallback odometry selalu tersinkronisasi
                    ox = self.last_odom_pose['x']
                    oy = self.last_odom_pose['y']
                    oyaw = self.last_odom_pose['yaw']
                    self.odom_to_map_offset = {
                        'x': float(tr.x) - ox,
                        'y': float(tr.y) - oy,
                        'yaw': yaw - oyaw
                    }
                return
            except Exception:
                pass

    def on_pose(self, msg):
        """Callback posisi AMR dari AMCL (/amcl_pose)."""
        p = msg.pose.pose
        q = p.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        cov = msg.pose.covariance
        sigma_xy = None
        sigma_yaw = None
        if len(cov) >= 36:
            sigma_x = math.sqrt(max(0.0, float(cov[0])))
            sigma_y = math.sqrt(max(0.0, float(cov[7])))
            sigma_xy = max(sigma_x, sigma_y)
            sigma_yaw = math.sqrt(max(0.0, float(cov[35])))
        
        with self.lock:
            self.last_amcl_time = time.time()
            self.has_map_pose = True
            self.pose_source = 'AMCL'
            self.robot_pose = {
                'x': round(p.position.x, 3),
                'y': round(p.position.y, 3),
                'yaw': round(yaw, 3)
            }
            if sigma_xy is not None and sigma_yaw is not None:
                self.amcl_cov = {
                    'sigma_xy': sigma_xy,
                    'sigma_yaw': sigma_yaw,
                    'stamp': self.last_amcl_time
                }
            ox = self.last_odom_pose['x']
            oy = self.last_odom_pose['y']
            oyaw = self.last_odom_pose['yaw']
            self.odom_to_map_offset = {
                'x': float(p.position.x) - ox,
                'y': float(p.position.y) - oy,
                'yaw': yaw - oyaw
            }

    def on_arduino_ready(self, msg):
        """Callback status kesiapan Arduino Bridge (/arduino/ready)."""
        with self.lock:
            self.arduino_ready = bool(msg.data)
            self.last_arduino_ready_time = time.time()

    def on_cmd_vel_listen(self, msg):
        """Callback monitor kecepatan perintah robot."""
        with self.lock:
            self.cmd_vel_current = {
                'linear': round(msg.linear.x, 3),
                'angular': round(msg.angular.z, 3)
            }

    def on_odom(self, msg):
        """Callback monitor kecepatan aktual & fallback posisi odometry robot (50Hz)."""
        p = msg.pose.pose
        q = p.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        now = time.time()
        with self.lock:
            self.last_odom_time = now
            lin = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
            ang = msg.twist.twist.angular.z
            self.odom_speed = {
                'linear': round(lin, 3),
                'angular': round(ang, 3)
            }
            self.last_odom_pose = {
                'x': float(p.position.x),
                'y': float(p.position.y),
                'yaw': float(yaw)
            }
            # Jika TF_MAP dan AMCL tidak update selama > 0.6 detik (atau belum pernah ada map pose)
            # gunakan Odometry terfusi agar pergerakan robot pada peta dashboard TIDAK PERNAH DIAM!
            tf_stale = (now - self.last_tf_time > 0.6) and (now - self.last_amcl_time > 0.6)
            if not self.has_map_pose or tf_stale:
                off = getattr(self, 'odom_to_map_offset', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
                self.pose_source = 'ODOM_FUSED' if self.has_map_pose else 'ODOM'
                self.robot_pose = {
                    'x': round(p.position.x + off['x'], 3),
                    'y': round(p.position.y + off['y'], 3),
                    'yaw': round(yaw + off['yaw'], 3)
                }

    def on_map_grid(self, msg):
        """Callback OccupancyGrid dari /map untuk mode Live ROS Map (SLAM / Nav2)."""
        global ACTIVE_MAP_FILE
        try:
            w = msg.info.width
            h = msg.info.height
            res = round(float(msg.info.resolution), 5)
            ox = round(float(msg.info.origin.position.x), 4)
            oy = round(float(msg.info.origin.position.y), 4)
            if w == 0 or h == 0 or not HAS_PIL:
                return
            arr = np.array(msg.data, dtype=np.int16).reshape((h, w))
            # Standar PGM: 254 = free (0), 0 = occupied (100), 205 = unknown (-1)
            img_arr = np.full((h, w), 205, dtype=np.uint8)
            img_arr[arr == 0] = 254
            img_arr[arr >= 50] = 0
            mask_mid = (arr > 0) & (arr < 50)
            if np.any(mask_mid):
                img_arr[mask_mid] = (254 - (arr[mask_mid] * 254 // 100)).astype(np.uint8)
            # Flip vertikal agar baris 0 di atas (sesuai konvensi PGM & map.js)
            img_arr = np.flipud(img_arr)
            pil_img = PILImage.fromarray(img_arr, mode='L')
            buf = BytesIO()
            pil_img.save(buf, format='PNG')
            png_bytes = buf.getvalue()
            meta = {
                'resolution': res,
                'origin': [ox, oy, 0.0],
                'width': w,
                'height': h,
                'source': 'live_slam'
            }
            with self.lock:
                self.latest_map_msg = msg
                self.live_map_png = png_bytes
                self.live_map_meta = meta

            # Auto-sinkronisasi file peta aktif HANYA jika Nav2 sedang berjalan aktif
            # Jangan auto-sinkronisasi jika Nav2 mati agar tidak menimpa pilihan peta manual user di dashboard!
            if is_navigation_active() and ACTIVE_MAP_FILE != 'live':
                cur_orig = MAP_METADATA.get('origin', [0.0, 0.0, 0.0])
                if abs(float(cur_orig[0]) - ox) > 0.05 or abs(float(cur_orig[1]) - oy) > 0.05:
                    matched_yaml = None
                    for d in get_maps_directories():
                        try:
                            for fname in sorted(os.listdir(d)):
                                if fname.endswith('.yaml'):
                                    ypath = os.path.join(d, fname)
                                    with open(ypath, 'r') as yf:
                                        ym = yaml.safe_load(yf) or {}
                                    yo = ym.get('origin', [0.0, 0.0, 0.0])
                                    if abs(float(yo[0]) - ox) <= 0.05 and abs(float(yo[1]) - oy) <= 0.05:
                                        matched_yaml = fname
                                        break
                        except Exception:
                            pass
                        if matched_yaml:
                            break
                    if matched_yaml and matched_yaml != ACTIVE_MAP_FILE:
                        self.get_logger().info(f'Auto-sync peta dashboard ke peta aktif Nav2: {matched_yaml}')
                        apply_mode_profile('real', custom_map_file=matched_yaml, save=True)
        except Exception as e:
            self.get_logger().warn(f'Gagal memproses /map OccupancyGrid: {e}')
    
    def on_delivery_status(self, msg):
        """Callback status delivery dari waypoint_manager."""
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.last_status_time = time.time()
                if data.get('mission'):
                    prev_phase = getattr(self, '_last_logged_phase', None)
                    prev_task_idx = getattr(self, '_last_logged_task_idx', None)

                    self.delivery_status = data['mission']
                    cur_phase = data['mission'].get('current_phase')
                    cur_task_idx = data['mission'].get('current_task_index', 0)
                    total_tasks = data['mission'].get('total_tasks', 1)

                    if cur_phase != prev_phase or cur_task_idx != prev_task_idx:
                        self._last_logged_phase = cur_phase
                        self._last_logged_task_idx = cur_task_idx
                        phase_names = {
                            'navigating_pickup': f'Menuju titik Pickup (Task {cur_task_idx+1}/{total_tasks})',
                            'waiting_pickup': f'Sampai di titik Pickup! Menunggu barang dimuat...',
                            'navigating_delivery': f'Menuju titik Delivery (Task {cur_task_idx+1}/{total_tasks})',
                            'waiting_delivery': f'Sampai di titik Delivery! Menunggu barang diambil...',
                            'returning_home': 'Mengarahkan AMR kembali ke titik awal (Home)...',
                            'completed': 'Misi Pengantaran SELESAI.',
                            'cancelled': 'Misi Pengantaran DIBATALKAN.'
                        }
                        desc = phase_names.get(cur_phase, f'Fase: {cur_phase}')
                        _append_navigation_log(f'[WAYPOINT] {desc}')

                    # Simpan ke history jika misi selesai (hanya sekali per misi)
                    mission_id = data['mission'].get('mission_id', '')
                    if (data['mission']['status'] in ('completed', 'cancelled')
                            and mission_id not in self._history_saved_ids):
                        self._history_saved_ids.add(mission_id)
                        save_to_history(data['mission'])
                else:
                    self.delivery_status = {'status': 'idle', 'current_phase': 'idle'}
        except json.JSONDecodeError:
            pass

    def on_delivery_log(self, msg):
        """Menerima stream log dari waypoint_manager dan menyalurkannya ke panel log dashboard."""
        try:
            line = msg.data.strip()
            if line:
                _append_navigation_log(line)
        except Exception:
            pass
    
    def check_stale_status(self):
        """Cek apakah status delivery beku (waypoint_manager mungkin mati)."""
        trigger_restart = False
        with self.lock:
            if self.delivery_status.get('status') in ('running', 'paused'):
                elapsed = time.time() - self.last_status_time
                if self.last_status_time > 0 and elapsed > 5.0:
                    self.get_logger().warn(
                        f'Status delivery beku {elapsed:.0f}s — '
                        f'waypoint_manager mungkin mati. Reset ke idle & auto-restart.')
                    self.delivery_status = {'status': 'idle', 'current_phase': 'idle'}
                    trigger_restart = True
        if trigger_restart:
            threading.Thread(
                target=ensure_waypoint_manager_running,
                kwargs={'wait_ready': False, 'reason': 'stale_status'},
                daemon=True
            ).start()
    
    def on_human_status(self, msg):
        """Callback status human awareness (/human_status)."""
        with self.lock:
            self.human_status = msg.data
            self.last_human_status_time = time.time()

    def on_human_state(self, msg):
        """Callback state human awareness (/human_state)."""
        with self.lock:
            self.human_state = msg.data
            self.last_human_state_time = time.time()

    def on_human_info(self, msg):
        """Callback detail deteksi human awareness (/human_info, JSON)."""
        try:
            info = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(info, dict):
            return
        with self.lock:
            self.human_info = info
            self.last_human_info_time = time.time()

    def on_voice_status(self, msg):
        """Callback status robot voice & bluetooth (/robot_voice/status)."""
        try:
            self.voice_status = json.loads(msg.data)
            self.last_voice_status_time = time.time()
        except Exception:
            pass
    
    def on_compressed_annotated_camera(self, msg):
        """Callback kamera ber-anotasi AI terkompresi JPEG (YOLO bounding box & HUD)."""
        self.last_annotated_time = time.time()
        now = time.time()
        if now - self.last_cam_time < 0.03:
            return
        self.last_cam_time = now
        with self.lock:
            self.latest_frame = bytes(msg.data)

    def on_annotated_camera(self, msg):
        """Callback kamera ber-anotasi AI (YOLO pose & bounding box)."""
        self.last_annotated_time = time.time()
        self.process_camera_frame(msg)

    def on_compressed_camera(self, msg):
        """Callback kamera terkompresi JPEG langsung dari robot (ultra-ringan bandwidth)."""
        self.last_comp_time = time.time()
        if time.time() - getattr(self, 'last_annotated_time', 0) < 1.5:
            return
        now = time.time()
        if now - self.last_cam_time < 0.05:  # Throttle ~20 FPS (sangat ringan di Wi-Fi & Jetson CPU)
            return
        self.last_cam_time = now
        with self.lock:
            self.latest_frame = bytes(msg.data)

    def on_camera(self, msg):
        """Callback kamera raw — abaikan jika stream compressed atau annotated aktif."""
        if time.time() - getattr(self, 'last_comp_time', 0) < 2.0:
            return
        if time.time() - getattr(self, 'last_annotated_time', 0) < 1.5:
            return
        self.process_camera_frame(msg)

    def process_camera_frame(self, msg):
        """Convert ROS Image ke JPEG untuk web streaming."""
        if self.bridge is None:
            return
        now = time.time()
        if now - self.last_cam_time < 0.05:  # Throttle ~20 FPS (mencegah penumpukan buffer)
            return
        self.last_cam_time = now
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            # Resize untuk performa optimal (max 420px lebar)
            h, w = frame.shape[:2]
            if w > 420:
                scale = 420.0 / w
                frame = cv2.resize(frame, (420, int(h * scale)), interpolation=cv2.INTER_NEAREST)
            # Encode ke JPEG (quality 50 untuk transfer instan tanpa lag)
            _, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 50])
            with self.lock:
                self.latest_frame = jpeg.tobytes()
        except Exception as e:
            self.get_logger().warn(f'Camera error: {e}')
    
    def send_delivery_tasks(self, tasks):
        """Kirim daftar task ke waypoint_manager (auto-restart jika mati)."""
        ready = ensure_waypoint_manager_running(
            wait_ready=True, timeout=6.0, reason='delivery_start'
        )
        if not ready:
            self.get_logger().error(
                'waypoint_manager belum terhubung ke /amr/delivery_tasks setelah auto-restart.'
            )
            _append_navigation_log(
                '[ERROR] waypoint_manager tidak merespons setelah restart otomatis.'
            )
            return False
        msg = String()
        msg.data = json.dumps({'tasks': tasks})
        self.task_pub.publish(msg)
        return True
    
    def send_control(self, command):
        """Kirim perintah kontrol ke waypoint_manager."""
        msg = String()
        msg.data = command
        self.control_pub.publish(msg)
    
    def send_cmd_vel(self, linear, angular):
        """Kirim velocity manual (joystick)."""
        twist = Twist()
        twist.linear.x = float(linear)
        twist.angular.z = float(angular)
        self.cmd_vel_pub.publish(twist)
        with self.lock:
            self.cmd_vel_current = {'linear': linear, 'angular': angular}

    def send_initial_pose(self, x, y, yaw=0.0, cov_xy=0.25, cov_yaw=0.0685):
        """Publish 2D Pose Estimate ke /initialpose untuk lokalisasi AMCL."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        # Covariance standar AMCL (x, y, yaw)
        cov = [0.0] * 36
        cov[0] = float(cov_xy)
        cov[7] = float(cov_xy)
        cov[35] = float(cov_yaw)
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)
        if hasattr(self, 'initialpose_pub_vol'):
            self.initialpose_pub_vol.publish(msg)
        with self.lock:
            self.robot_pose = {
                'x': round(float(x), 3),
                'y': round(float(y), 3),
                'yaw': round(float(yaw), 3)
            }
        self.get_logger().info(f'Initial Pose dikirim ke /initialpose: ({x:.2f}, {y:.2f}, yaw={yaw:.2f})')

    def request_global_localization(self):
        """Panggil service /reinitialize_global_localization untuk menyebarkan partikel AMCL."""
        if not self.relocalize_client:
            try:
                subprocess.Popen(
                    ['ros2', 'service', 'call', '/reinitialize_global_localization', 'std_srvs/srv/Empty', '{}'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
                return True
            except Exception:
                return False
        try:
            if not self.relocalize_client.service_is_ready():
                ready = self.relocalize_client.wait_for_service(timeout_sec=1.5)
                if not ready:
                    return False
            req = Empty.Request()
            self.relocalize_client.call_async(req)
            return True
        except Exception as e:
            self.get_logger().error(f'Error call /reinitialize_global_localization: {e}')
            return False

    def request_nomotion_update(self):
        """Panggil service /request_nomotion_update secara non-blocking agar AMCL segera mengunci scan saat diam."""
        cli = getattr(self, 'nomotion_client', None)
        if cli is None:
            return False
        try:
            if not cli.service_is_ready():
                return False
            cli.call_async(Empty.Request())
            return True
        except Exception:
            return False


# =====================================================================
# FLASK APPLICATION
# =====================================================================
app = Flask(__name__,
            template_folder=TEMPLATE_DIR,
            static_folder=STATIC_DIR)
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0


@app.after_request
def add_no_cache_headers(response):
    """Pastikan browser selalu mengambil file HTML dan JS terbaru tanpa tersangkut di disk cache."""
    content_type = response.headers.get('Content-Type', '')
    if 'text/html' in content_type or 'javascript' in content_type:
        response.headers['Cache-Control'] = 'no-cache, no-store, must-revalidate, max-age=0'
        response.headers['Pragma'] = 'no-cache'
        response.headers['Expires'] = '0'
    return response


# Global reference ke ROS2 node
ros_node = None

# Load waypoints config
def load_env_file():
    """Load variabel lingkungan dari file .env lokal."""
    env_paths = [
        os.path.join(PKG_PATH, 'config', '.env'),
        os.path.join(os.path.dirname(__file__), '..', 'config', '.env'),
    ]
    for ws_root in get_workspace_roots():
        env_paths.extend([
            os.path.join(ws_root, 'src', 'amr_dashboard', 'config', '.env'),
            os.path.join(ws_root, 'build', 'amr_dashboard', 'config', '.env'),
            os.path.join(ws_root, '.env'),
        ])
    for path in env_paths:
        if os.path.exists(path):
            try:
                with open(path, 'r') as f:
                    for line in f:
                        line = line.strip()
                        if line and not line.startswith('#') and '=' in line:
                            k, v = line.split('=', 1)
                            os.environ[k.strip()] = v.strip().strip('"\'')
                print(f'[CONFIG] Loaded environment variables dari {path}')
                return
            except Exception as e:
                print(f'[WARN] Gagal membaca {path}: {e}')


def _copy_home(hp):
    if not isinstance(hp, dict):
        return {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    return {
        'x': round(float(hp.get('x', 0.0)), 3),
        'y': round(float(hp.get('y', 0.0)), 3),
        'yaw': round(float(hp.get('yaw', 0.0)), 3),
    }


def _copy_points(pts):
    if not isinstance(pts, list):
        return []
    return [copy.deepcopy(p) for p in pts if isinstance(p, dict)]


def _get_active_map_key():
    with CONFIG_LOCK:
        key = _normalize_map_key(ACTIVE_MAP_FILE)
        if key:
            return key
        prof = waypoints_config.get('profiles', {}).get('real', {})
        return _normalize_map_key(prof.get('map_file')) or 'live'


def _ensure_map_config(map_key, seed_home=None, seed_points=None):
    key = _normalize_map_key(map_key) or 'live'
    with CONFIG_LOCK:
        if 'map_configs' not in waypoints_config or not isinstance(waypoints_config['map_configs'], dict):
            waypoints_config['map_configs'] = {}
        mc = waypoints_config['map_configs'].get(key)
        if not isinstance(mc, dict):
            mc = {
                'home_position': _copy_home(seed_home),
                'predefined_points': _copy_points(seed_points),
            }
            waypoints_config['map_configs'][key] = mc
        else:
            mc['home_position'] = _copy_home(mc.get('home_position'))
            mc['predefined_points'] = _copy_points(mc.get('predefined_points'))
        return mc


def _sync_active_map_to_profile(mode='real'):
    """Sinkronkan titik & home dari peta aktif ke root & profiles['real'] untuk kompatibilitas node ROS2."""
    with CONFIG_LOCK:
        waypoints_config['operation_mode'] = 'real'
        if 'profiles' not in waypoints_config or not isinstance(waypoints_config['profiles'], dict):
            waypoints_config['profiles'] = {}
        waypoints_config['profiles'].pop('sim', None)
        if 'real' not in waypoints_config['profiles'] or not isinstance(waypoints_config['profiles']['real'], dict):
            waypoints_config['profiles']['real'] = {
                'map_file': 'peta_1b.yaml',
                'home_position': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
                'predefined_points': [],
                'settings': {
                    'max_linear_speed': 0.35,
                    'max_angular_speed': 0.8,
                    'waypoint_pause_duration': 3,
                    'auto_return_home': True,
                }
            }
        prof = waypoints_config['profiles']['real']
        map_key = _normalize_map_key(ACTIVE_MAP_FILE) or _normalize_map_key(prof.get('map_file')) or 'live'
        mc = _ensure_map_config(map_key)
        prof['map_file'] = map_key
        prof['home_position'] = _copy_home(mc.get('home_position'))
        prof['predefined_points'] = _copy_points(mc.get('predefined_points'))
        waypoints_config['home_position'] = _copy_home(mc.get('home_position'))
        waypoints_config['predefined_points'] = _copy_points(mc.get('predefined_points'))
        waypoints_config['settings'] = copy.deepcopy(prof.get('settings', waypoints_config.get('settings', {})))
        return mc


def _pick_fallback_map_for_mode(mode='real', exclude_key=''):
    disk_maps = sorted(_disk_map_filenames())
    avail = [m for m in disk_maps if m != exclude_key]
    if not avail:
        return 'live'
    for pref in ('peta_1b.yaml', 'peta_l1_ddc.yaml', 'digital_center_l1.yaml'):
        if pref in avail:
            return pref
    return avail[0]


def _prune_orphan_map_configs():
    """Hapus otomatis konfigurasi titik untuk file peta .yaml yang sudah tidak ada di disk."""
    dirs = get_maps_directories()
    if not dirs:
        return False
    disk_maps = _disk_map_filenames()
    changed = False
    with CONFIG_LOCK:
        map_configs = waypoints_config.get('map_configs', {})
        if isinstance(map_configs, dict):
            orphans = [k for k in list(map_configs.keys()) if k != 'live' and k not in disk_maps]
            for k in orphans:
                map_configs.pop(k, None)
                changed = True
                print(f'[CONFIG] Auto-hapus titik untuk peta yang hilang dari disk: {k}')
        profiles = waypoints_config.get('profiles', {})
        if isinstance(profiles, dict):
            if 'sim' in profiles:
                profiles.pop('sim', None)
                changed = True
            prof = profiles.get('real')
            if isinstance(prof, dict):
                mf = _normalize_map_key(prof.get('map_file'))
                if mf and mf != 'live' and mf not in disk_maps:
                    rep = _pick_fallback_map_for_mode('real', exclude_key=mf)
                    prof['map_file'] = rep
                    rep_mc = _ensure_map_config(rep)
                    prof['predefined_points'] = _copy_points(rep_mc.get('predefined_points'))
                    prof['home_position'] = _copy_home(rep_mc.get('home_position'))
                    changed = True
    return changed


def save_waypoints_config():
    """Simpan waypoints_config ke install share dan src agar persisten."""
    paths = [os.path.join(PKG_PATH, 'config', 'waypoints.yaml')]
    for ws_root in get_workspace_roots():
        cand = os.path.join(ws_root, 'src', 'amr_dashboard', 'config', 'waypoints.yaml')
        if cand not in paths:
            paths.append(cand)
    saved_any = False
    with CONFIG_LOCK:
        snapshot = copy.deepcopy(waypoints_config)
    for cfg_path in paths:
        try:
            if os.path.exists(os.path.dirname(cfg_path)):
                with open(cfg_path, 'w') as f:
                    yaml.dump(snapshot, f, default_flow_style=False, allow_unicode=True)
                saved_any = True
        except Exception as e:
            print(f'[WARN] Gagal menyimpan waypoints.yaml ke {cfg_path}: {e}')
    return saved_any


def apply_mode_profile(mode='real', custom_map_file=None, save=True):
    """Aktifkan profil robot fisik dan muat peta beserta titik khusus peta tersebut."""
    with CONFIG_LOCK:
        waypoints_config['operation_mode'] = 'real'

        if 'profiles' not in waypoints_config or not isinstance(waypoints_config['profiles'], dict):
            waypoints_config['profiles'] = {}
        waypoints_config['profiles'].pop('sim', None)

        default_map = 'peta_1b.yaml'
        if 'real' not in waypoints_config['profiles'] or not isinstance(waypoints_config['profiles']['real'], dict):
            waypoints_config['profiles']['real'] = {
                'map_file': default_map,
                'home_position': _copy_home(waypoints_config.get('home_position')),
                'predefined_points': _copy_points(waypoints_config.get('predefined_points')),
                'settings': copy.deepcopy(waypoints_config.get('settings', {
                    'max_linear_speed': 0.35,
                    'max_angular_speed': 0.8,
                    'waypoint_pause_duration': 3,
                    'auto_return_home': True
                }))
            }

        prof = waypoints_config['profiles']['real']
        if custom_map_file:
            clean = _normalize_map_key(custom_map_file)
            if clean:
                prof['map_file'] = clean

        map_to_load = _normalize_map_key(prof.get('map_file')) or default_map
        find_map_files(map_to_load)
        _ensure_map_config(ACTIVE_MAP_FILE)
        _sync_active_map_to_profile('real')
        if save:
            save_waypoints_config()
        pts_len = len(waypoints_config.get('predefined_points', []))
    if ros_node is not None:
        ros_node.send_control('reload_config')
    print(f'[MAP] Peta aktif: {ACTIVE_MAP_FILE} | Titik: {pts_len}')


def delete_map_by_name(map_name):
    """Hapus file peta (.yaml + gambar .pgm) dari seluruh direktori maps dan hapus seluruh titik terkait."""
    raw = str(map_name or '').strip()
    if not raw or '/' in raw or '\\' in raw or '..' in raw:
        return {'success': False, 'status': 400, 'error': 'Nama file peta tidak valid.'}

    target_key = _normalize_map_key(raw)
    if not target_key or target_key == 'live':
        return {'success': False, 'status': 400, 'error': 'Topik Live ROS /map bukan file permanen dan tidak dapat dihapus.'}

    active_before = _get_active_map_key()
    if is_navigation_active() and active_before == target_key:
        return {
            'success': False,
            'status': 409,
            'error': 'Hentikan Navigasi terlebih dahulu sebelum menghapus peta yang sedang dijalankan Nav2.'
        }

    deleted_files = []
    stem = os.path.splitext(target_key)[0]
    for d in get_maps_directories():
        if not os.path.isdir(d):
            continue
        dir_real = os.path.realpath(d)
        yaml_path = os.path.join(d, target_key)
        img_candidates = [os.path.join(d, f'{stem}.pgm')]

        if os.path.isfile(yaml_path):
            try:
                with open(yaml_path, 'r') as yf:
                    ym = yaml.safe_load(yf) or {}
                img_field = str(ym.get('image', '')).strip()
                if img_field:
                    img_candidates.insert(0, os.path.join(d, img_field))
                    img_candidates.append(os.path.join(d, os.path.basename(img_field)))
            except Exception:
                pass
            try:
                os.remove(yaml_path)
                deleted_files.append(yaml_path)
            except Exception as e:
                print(f'[WARN] Gagal menghapus {yaml_path}: {e}')

        seen_imgs = set()
        for img_cand in img_candidates:
            try:
                cand_real = os.path.realpath(img_cand)
            except Exception:
                continue
            if cand_real in seen_imgs:
                continue
            seen_imgs.add(cand_real)
            if not (cand_real.startswith(dir_real + os.sep)):
                continue
            if os.path.isfile(cand_real):
                try:
                    os.remove(cand_real)
                    deleted_files.append(cand_real)
                except Exception as e:
                    print(f'[WARN] Gagal menghapus {cand_real}: {e}')

    with CONFIG_LOCK:
        map_configs = waypoints_config.setdefault('map_configs', {})
        removed_mc = map_configs.pop(target_key, None)
        removed_points_count = len(removed_mc.get('predefined_points', [])) if isinstance(removed_mc, dict) else 0

        if not deleted_files and removed_mc is None:
            return {'success': False, 'status': 404, 'error': f'File peta "{target_key}" tidak ditemukan.'}

        profiles = waypoints_config.get('profiles', {})
        if isinstance(profiles, dict):
            profiles.pop('sim', None)
            prof = profiles.get('real')
            if isinstance(prof, dict) and _normalize_map_key(prof.get('map_file')) == target_key:
                rep = _pick_fallback_map_for_mode('real', exclude_key=target_key)
                prof['map_file'] = rep
                rep_mc = _ensure_map_config(rep)
                prof['predefined_points'] = _copy_points(rep_mc.get('predefined_points'))
                prof['home_position'] = _copy_home(rep_mc.get('home_position'))

        switched_active = (active_before == target_key)
        if switched_active:
            rep = _pick_fallback_map_for_mode('real', exclude_key=target_key)
            apply_mode_profile('real', custom_map_file=rep, save=True)
        else:
            _sync_active_map_to_profile('real')
            save_waypoints_config()

        res_points = _copy_points(waypoints_config.get('predefined_points', []))
        res_home = _copy_home(waypoints_config.get('home_position'))

    return {
        'success': True,
        'status': 200,
        'deleted_map': target_key,
        'deleted_files': deleted_files,
        'deleted_points_count': removed_points_count,
        'switched_active_map': switched_active,
        'map_file': ACTIVE_MAP_FILE,
        'available_maps': list_available_maps(),
        'points': res_points,
        'home': res_home,
        'message': (
            f'Peta "{target_key}" dan {removed_points_count} titik terkait berhasil dihapus.'
            + (f' Peta aktif dialihkan ke "{ACTIVE_MAP_FILE}".' if switched_active else '')
        )
    }


def load_waypoints_config():
    global waypoints_config
    load_env_file()
    config_paths = []
    for ws_root in get_workspace_roots():
        config_paths.append(os.path.join(ws_root, 'src', 'amr_dashboard', 'config', 'waypoints.yaml'))
    config_paths.extend([
        os.path.join(PKG_PATH, 'config', 'waypoints.yaml'),
        os.path.join(os.path.dirname(__file__), '..', 'config', 'waypoints.yaml'),
    ])
    with CONFIG_LOCK:
        loaded = False
        for path in config_paths:
            if os.path.exists(path):
                with open(path, 'r') as f:
                    waypoints_config = yaml.safe_load(f) or {}
                print(f'[CONFIG] Loaded waypoints dari {path}')
                loaded = True
                break
        if not loaded:
            print('[WARN] waypoints.yaml tidak ditemukan, menggunakan default.')
            waypoints_config = {
                'operation_mode': 'real',
                'predefined_points': [],
                'home_position': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
                'settings': {
                    'max_linear_speed': 0.35,
                    'max_angular_speed': 0.8,
                    'waypoint_pause_duration': 3,
                    'auto_return_home': True
                }
            }

        # Bersihkan profil simulasi lama jika masih tersisa di file waypoints.yaml
        cleaned_sim = False
        if waypoints_config.get('operation_mode') != 'real':
            waypoints_config['operation_mode'] = 'real'
            cleaned_sim = True
        profiles = waypoints_config.get('profiles', {})
        if isinstance(profiles, dict) and 'sim' in profiles:
            profiles.pop('sim', None)
            cleaned_sim = True

        # Migrasi satu kali dari format lama (titik per-profil) ke per-peta (map_configs)
        migrated = False
        if 'map_configs' not in waypoints_config or not isinstance(waypoints_config['map_configs'], dict):
            waypoints_config['map_configs'] = {}
            migrated = True
            prof_real = profiles.get('real', {}) if isinstance(profiles, dict) else {}
            if isinstance(prof_real, dict):
                pmap = _normalize_map_key(prof_real.get('map_file'))
                if pmap and pmap not in waypoints_config['map_configs']:
                    waypoints_config['map_configs'][pmap] = {
                        'home_position': _copy_home(prof_real.get('home_position', waypoints_config.get('home_position'))),
                        'predefined_points': _copy_points(prof_real.get('predefined_points', waypoints_config.get('predefined_points'))),
                    }
            fallback_map = _normalize_map_key(prof_real.get('map_file')) if isinstance(prof_real, dict) else ''
            fallback_map = fallback_map or 'peta_1b.yaml'
            if fallback_map not in waypoints_config['map_configs']:
                waypoints_config['map_configs'][fallback_map] = {
                    'home_position': _copy_home(waypoints_config.get('home_position')),
                    'predefined_points': _copy_points(waypoints_config.get('predefined_points')),
                }

        pruned = _prune_orphan_map_configs()
        apply_mode_profile('real', save=cleaned_sim or migrated or pruned)


# =====================================================================
# SLAM MAPPING PROCESS MANAGER & MAP SAVER
# =====================================================================
MAPPING_PROC = None
MAPPING_LOCK = threading.Lock()
MAPPING_LOGS = []


def _append_mapping_log(line):
    global MAPPING_LOGS
    ts = datetime.now().strftime('%H:%M:%S')
    MAPPING_LOGS.append(f'[{ts}] {line}')
    if len(MAPPING_LOGS) > 80:
        MAPPING_LOGS = MAPPING_LOGS[-80:]


def _read_mapping_stdout(proc):
    try:
        for line in iter(proc.stdout.readline, ''):
            if not line:
                break
            clean = line.strip()
            if clean:
                _append_mapping_log(clean)
    except Exception:
        pass


CAMERA_PROC = None
CAMERA_LOCK = threading.Lock()
HUMAN_NODE_PROC = None
HUMAN_NODE_LOCK = threading.Lock()
WAYPOINT_MANAGER_PROC = None
WAYPOINT_MANAGER_LOCK = threading.Lock()
WAYPOINT_MANAGER_LAST_START = 0.0
DASHBOARD_START_TIME = time.time()


def _read_waypoint_manager_stdout(proc):
    """Salurkan output/error waypoint_manager hasil auto-restart ke log navigasi."""
    try:
        for line in iter(proc.stdout.readline, ''):
            if not line:
                break
            clean = line.strip()
            if clean:
                print(f'[WAYPOINT_MANAGER] {clean}')
                if any(k in clean for k in ('ERROR', 'WARN', 'Traceback', 'Exception', 'Error')):
                    _append_navigation_log(f'[WM] {clean}')
    except Exception:
        pass


def is_waypoint_manager_active():
    """Cek apakah node waypoint_manager sedang aktif (subscriber ROS2, child proc, atau OS pgrep)."""
    if ros_node is not None:
        try:
            if ros_node.task_pub.get_subscription_count() > 0:
                return True
        except Exception:
            pass
    with WAYPOINT_MANAGER_LOCK:
        if WAYPOINT_MANAGER_PROC is not None and WAYPOINT_MANAGER_PROC.poll() is None:
            return True
    try:
        res = subprocess.run(
            ['pgrep', '-f', '(lib/amr_dashboard/waypoint_manager|waypoint_manager\\.py|ros2 run amr_dashboard waypoint_manager)'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
        )
        return res.returncode == 0 and bool(res.stdout.strip())
    except Exception:
        return False


def ensure_waypoint_manager_running(wait_ready=False, timeout=6.0, reason='watchdog'):
    """Pastikan waypoint_manager aktif (pengganti respawn=True untuk ROS 2 Foxy)."""
    global WAYPOINT_MANAGER_PROC, WAYPOINT_MANAGER_LAST_START

    # Fast-path: sudah ada subscriber aktif di /amr/delivery_tasks
    if ros_node is not None:
        try:
            if ros_node.task_pub.get_subscription_count() > 0:
                return True
        except Exception:
            pass

    proc_ref = None
    with WAYPOINT_MANAGER_LOCK:
        alive = (WAYPOINT_MANAGER_PROC is not None and WAYPOINT_MANAGER_PROC.poll() is None)
        if not alive:
            try:
                res = subprocess.run(
                    ['pgrep', '-f', '(lib/amr_dashboard/waypoint_manager|waypoint_manager\\.py|ros2 run amr_dashboard waypoint_manager)'],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
                )
                alive = (res.returncode == 0 and bool(res.stdout.strip()))
            except Exception:
                alive = False

        if not alive:
            now = time.time()
            cooldown = 3.0 if wait_ready else 10.0
            if (now - WAYPOINT_MANAGER_LAST_START) >= cooldown:
                setup_parts = get_ros_launch_prefix()
                setup_parts.append('exec ros2 run amr_dashboard waypoint_manager')
                full_cmd = ' && '.join(setup_parts)
                try:
                    WAYPOINT_MANAGER_PROC = subprocess.Popen(
                        ['/bin/bash', '-c', full_cmd],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        text=True,
                        bufsize=1,
                        preexec_fn=os.setsid
                    )
                    WAYPOINT_MANAGER_LAST_START = now
                    proc_ref = WAYPOINT_MANAGER_PROC
                    threading.Thread(
                        target=_read_waypoint_manager_stdout,
                        args=(WAYPOINT_MANAGER_PROC,),
                        daemon=True
                    ).start()
                    msg = f'[WATCHDOG] waypoint_manager tidak aktif ({reason}) — menjalankan ulang otomatis...'
                    _append_navigation_log(msg)
                    print(msg)
                    if ros_node is not None:
                        ros_node.get_logger().warn(msg)
                except Exception as e:
                    err = f'[WATCHDOG] Gagal auto-restart waypoint_manager: {e}'
                    _append_navigation_log(err)
                    print(err)
                    return False
        else:
            proc_ref = WAYPOINT_MANAGER_PROC

    if wait_ready and ros_node is not None:
        deadline = time.time() + max(0.5, float(timeout))
        while time.time() < deadline:
            try:
                if ros_node.task_pub.get_subscription_count() > 0:
                    return True
            except Exception:
                pass
            if proc_ref is not None and proc_ref.poll() is not None:
                break
            time.sleep(0.15)
        try:
            return ros_node.task_pub.get_subscription_count() > 0
        except Exception:
            return False

    return is_waypoint_manager_active()


def stop_waypoint_manager_process():
    """Hentikan child process waypoint_manager yang di-spawn oleh watchdog dashboard."""
    global WAYPOINT_MANAGER_PROC
    with WAYPOINT_MANAGER_LOCK:
        proc = WAYPOINT_MANAGER_PROC
        WAYPOINT_MANAGER_PROC = None
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=3.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass


# =====================================================================
# ASYNC RUNTIME PROCESS STATE CACHE (ZERO-LATENCY FOR TELEOP)
# =====================================================================
RUNTIME_CACHE = {
    'slam_active': False,
    'arduino_active': False,
    'arduino_ready': False,
    'nav_active': False,
    'nav_ready': False,
    'camera_active': False,
    'camera_ready': False,
    'human_node_active': False,
    'human_node_ready': False,
    'waypoint_manager_active': False,
    'last_updated': 0
}

def _update_process_states_loop():
    """Background loop setiap 2.0s untuk cek proses di OS tanpa memblokir HTTP teleop."""
    global NAVIGATION_READY
    while True:
        try:
            # 1. Cek SLAM Mapping
            slam_act = False
            with MAPPING_LOCK:
                if MAPPING_PROC is not None and MAPPING_PROC.poll() is None:
                    slam_act = True
            if not slam_act:
                try:
                    res = subprocess.run(['pgrep', '-f', '(async_slam_toolbox_node|real_mapping\\.launch\\.py)'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                    slam_act = (res.returncode == 0 and bool(res.stdout.strip()))
                except Exception:
                    pass

            # 2. Cek Arduino Bridge
            ard_act = False
            with ARDUINO_LOCK:
                if ARDUINO_PROC is not None and ARDUINO_PROC.poll() is None:
                    ard_act = True
            if not ard_act:
                try:
                    res = subprocess.run(['pgrep', '-f', 'arduino_bridge'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                    ard_act = (res.returncode == 0 and bool(res.stdout.strip()))
                except Exception:
                    pass

            # 3. Cek Navigation (Nav2)
            nav_act = False
            with NAVIGATION_LOCK:
                if NAVIGATION_PROC is not None and NAVIGATION_PROC.poll() is None:
                    nav_act = True
            if not nav_act:
                try:
                    res = subprocess.run(['pgrep', '-f', '(real_navigation\\.launch\\.py|bt_navigator)'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                    nav_act = (res.returncode == 0 and bool(res.stdout.strip()))
                except Exception:
                    pass

            if not nav_act:
                NAVIGATION_READY = False
                nav_rdy = False
            else:
                nav_rdy = NAVIGATION_READY
                if not nav_rdy:
                    # Jika diluncurkan dari terminal luar dan bt_navigator + TF map sudah aktif
                    try:
                        res_bt = subprocess.run(['pgrep', '-f', 'bt_navigator'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                        bt_ok = (res_bt.returncode == 0 and bool(res_bt.stdout.strip()))
                        tf_ok = (ros_node is not None and getattr(ros_node, 'has_map_pose', False))
                        with NAVIGATION_LOCK:
                            ext_launch = (NAVIGATION_PROC is None)
                        if bt_ok and tf_ok and ext_launch:
                            NAVIGATION_READY = True
                            nav_rdy = True
                    except Exception:
                        pass

            # 4. Cek Kamera (camera_publisher)
            cam_act = False
            with CAMERA_LOCK:
                if CAMERA_PROC is not None and CAMERA_PROC.poll() is None:
                    cam_act = True
            if not cam_act:
                try:
                    res = subprocess.run(['pgrep', '-f', 'camera_publisher'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                    cam_act = (res.returncode == 0 and bool(res.stdout.strip()))
                except Exception:
                    pass

            # 5. Cek Human Awareness Node (YOLO AI)
            human_act = False
            with HUMAN_NODE_LOCK:
                if HUMAN_NODE_PROC is not None and HUMAN_NODE_PROC.poll() is None:
                    human_act = True
            if not human_act:
                try:
                    res = subprocess.run(['pgrep', '-f', 'human_awareness_node'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                    human_act = (res.returncode == 0 and bool(res.stdout.strip()))
                except Exception:
                    pass

            # Hitung kesiapan aktual (ready)
            ard_rdy = False
            if ard_act and ros_node is not None:
                with ros_node.lock:
                    if getattr(ros_node, 'last_arduino_ready_time', 0.0) > 0.0:
                        ard_rdy = bool(ros_node.arduino_ready and (time.time() - ros_node.last_arduino_ready_time < 3.0))
                    elif (time.time() - getattr(ros_node, 'last_odom_time', 0.0)) < 1.5:
                        ard_rdy = True

            cam_rdy = False
            if cam_act and ros_node is not None:
                with ros_node.lock:
                    if (time.time() - getattr(ros_node, 'last_cam_time', 0.0) < 3.0) and (ros_node.latest_frame is not None):
                        cam_rdy = True

            human_rdy = False
            if human_act and ros_node is not None:
                with ros_node.lock:
                    last_h = max(
                        getattr(ros_node, 'last_human_status_time', 0.0),
                        getattr(ros_node, 'last_human_state_time', 0.0),
                        getattr(ros_node, 'last_human_info_time', 0.0)
                    )
                    if (time.time() - last_h) < 4.0:
                        human_rdy = True

            # 6. Watchdog Waypoint Manager (pengganti respawn=True untuk ROS 2 Foxy)
            wm_act = is_waypoint_manager_active()
            if not wm_act and ros_node is not None and (time.time() - DASHBOARD_START_TIME) > 10.0:
                wm_act = ensure_waypoint_manager_running(
                    wait_ready=False, reason='background_watchdog'
                )

            RUNTIME_CACHE['slam_active'] = slam_act
            RUNTIME_CACHE['arduino_active'] = ard_act
            RUNTIME_CACHE['arduino_ready'] = ard_rdy
            RUNTIME_CACHE['nav_active'] = nav_act
            RUNTIME_CACHE['nav_ready'] = nav_rdy
            RUNTIME_CACHE['camera_active'] = cam_act
            RUNTIME_CACHE['camera_ready'] = cam_rdy
            RUNTIME_CACHE['human_node_active'] = human_act
            RUNTIME_CACHE['human_node_ready'] = human_rdy
            RUNTIME_CACHE['waypoint_manager_active'] = wm_act
            RUNTIME_CACHE['last_updated'] = time.time()
        except Exception:
            pass
        time.sleep(2.0)

_proc_cache_thread = threading.Thread(target=_update_process_states_loop, daemon=True)
_proc_cache_thread.start()


def is_slam_active():
    """Cek apakah SLAM Mapping sedang berjalan (instant O(1))."""
    with MAPPING_LOCK:
        if MAPPING_PROC is not None and MAPPING_PROC.poll() is None:
            return True
    return bool(RUNTIME_CACHE.get('slam_active', False))


def stop_slam_process():
    """Hentikan proses real_mapping.launch.py dan bersihkan node SLAM."""
    global MAPPING_PROC
    with MAPPING_LOCK:
        proc = MAPPING_PROC
        MAPPING_PROC = None
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=3.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    subprocess.run(
        ['pkill', '-9', '-f', '(real_mapping\\.launch\\.py|async_slam_toolbox_node|rplidar_bridge\\.py|rplidar_composition|arduino_bridge\\.py|laser_filter_node\\.py|static_transform_publisher)'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    _append_mapping_log('[STOP] Proses SLAM Mapping dihentikan.')


# =====================================================================
# ARDUINO BRIDGE PROCESS MANAGER
# =====================================================================
ARDUINO_PROC = None
ARDUINO_LOCK = threading.Lock()


def is_arduino_active():
    """Cek apakah Arduino Bridge sedang berjalan (instant O(1))."""
    with ARDUINO_LOCK:
        if ARDUINO_PROC is not None and ARDUINO_PROC.poll() is None:
            return True
    return bool(RUNTIME_CACHE.get('arduino_active', False))


def is_arduino_ready():
    """Cek apakah Arduino Bridge aktif dan hardware encoder/serial sudah diverifikasi siap."""
    if not is_arduino_active():
        return False
    if ros_node is not None:
        with ros_node.lock:
            if getattr(ros_node, 'last_arduino_ready_time', 0.0) > 0.0:
                return bool(ros_node.arduino_ready and (time.time() - ros_node.last_arduino_ready_time < 3.0))
            if (time.time() - getattr(ros_node, 'last_odom_time', 0.0)) < 1.5:
                return True
    return bool(RUNTIME_CACHE.get('arduino_ready', False))


def stop_arduino_process():
    """Hentikan proses arduino_bridge.py."""
    global ARDUINO_PROC
    with ARDUINO_LOCK:
        proc = ARDUINO_PROC
        ARDUINO_PROC = None
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=2.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    subprocess.run(
        ['pkill', '-f', 'arduino_bridge\\.py'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )


# =====================================================================
# REAL NAVIGATION (NAV2) PROCESS MANAGER
# =====================================================================
NAVIGATION_PROC = None
NAVIGATION_LOCK = threading.Lock()
NAVIGATION_LOGS = []
NAVIGATION_READY = False


def _append_navigation_log(line):
    global NAVIGATION_LOGS, NAVIGATION_READY
    if ('[SIAP NAVIGASI]' in line) or ('Managed nodes are active' in line):
        NAVIGATION_READY = True
        RUNTIME_CACHE['nav_ready'] = True
    ts = datetime.now().strftime('%H:%M:%S')
    NAVIGATION_LOGS.append(f'[{ts}] {line}')
    if len(NAVIGATION_LOGS) > 80:
        NAVIGATION_LOGS = NAVIGATION_LOGS[-80:]


def _read_navigation_stdout(proc):
    try:
        for line in iter(proc.stdout.readline, ''):
            if not line:
                break
            clean = line.strip()
            if clean:
                _append_navigation_log(clean)
    except Exception:
        pass


def is_navigation_active():
    """Cek apakah Nav2 / Real Navigation sedang berjalan (instant O(1))."""
    with NAVIGATION_LOCK:
        if NAVIGATION_PROC is not None and NAVIGATION_PROC.poll() is None:
            return True
    return bool(RUNTIME_CACHE.get('nav_active', False))


def is_navigation_ready():
    """Cek apakah seluruh stack Nav2 (Peta + LiDAR + AMCL + Action Server) sudah siap mengantar."""
    if not is_navigation_active():
        return False
    return bool(NAVIGATION_READY or RUNTIME_CACHE.get('nav_ready', False))


def stop_navigation_process():
    """Hentikan proses real_navigation.launch.py dan bersihkan semua node Nav2 & sensor terkait."""
    global NAVIGATION_PROC, NAVIGATION_READY
    NAVIGATION_READY = False
    RUNTIME_CACHE['nav_ready'] = False
    with NAVIGATION_LOCK:
        proc = NAVIGATION_PROC
        NAVIGATION_PROC = None
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=3.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    subprocess.run(
        ['pkill', '-9', '-f', '(real_navigation\\.launch\\.py|localization_launch\\.py|navigation_launch\\.py|map_server|amcl|bt_navigator|controller_server|planner_server|recoveries_server|waypoint_follower|lifecycle_manager|adaptive_velocity_node|rplidar_bridge\\.py|rplidar_composition|arduino_bridge\\.py|laser_filter_node\\.py|static_transform_publisher)'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    _append_navigation_log('[STOP] Proses Navigasi (Nav2) dihentikan.')


# =====================================================================
# CAMERA PROCESS MANAGER
# =====================================================================
def is_camera_active():
    """Cek apakah Camera Publisher sedang berjalan (instant O(1))."""
    with CAMERA_LOCK:
        if CAMERA_PROC is not None and CAMERA_PROC.poll() is None:
            return True
    return bool(RUNTIME_CACHE.get('camera_active', False))


def is_camera_ready():
    """Cek apakah Camera Publisher aktif dan sudah mempublikasikan frame gambar secara stabil."""
    if not is_camera_active():
        return False
    if ros_node is not None:
        with ros_node.lock:
            return (time.time() - getattr(ros_node, 'last_cam_time', 0.0) < 3.0) and (ros_node.latest_frame is not None)
    return bool(RUNTIME_CACHE.get('camera_ready', False))


def stop_camera_process():
    """Hentikan proses camera_publisher.py."""
    global CAMERA_PROC
    with CAMERA_LOCK:
        proc = CAMERA_PROC
        CAMERA_PROC = None
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=2.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    subprocess.run(
        ['pkill', '-f', 'camera_publisher'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    if ros_node is not None:
        with ros_node.lock:
            ros_node.latest_frame = None


# =====================================================================
# HUMAN AWARENESS AI PROCESS MANAGER
# =====================================================================
def is_human_node_active():
    """Cek apakah Human Awareness Node (YOLO AI) sedang berjalan (instant O(1))."""
    with HUMAN_NODE_LOCK:
        if HUMAN_NODE_PROC is not None and HUMAN_NODE_PROC.poll() is None:
            return True
    return bool(RUNTIME_CACHE.get('human_node_active', False))


def is_human_node_ready():
    """Cek apakah Human Awareness AI aktif dan model YOLO sudah selesai di-load serta mengirim deteksi."""
    if not is_human_node_active():
        return False
    if ros_node is not None:
        with ros_node.lock:
            last_any = max(
                getattr(ros_node, 'last_human_status_time', 0.0),
                getattr(ros_node, 'last_human_state_time', 0.0),
                getattr(ros_node, 'last_human_info_time', 0.0)
            )
            return (time.time() - last_any) < 4.0
    return bool(RUNTIME_CACHE.get('human_node_ready', False))


def stop_human_node_process():
    """Hentikan proses human_awareness_node.py."""
    global HUMAN_NODE_PROC
    with HUMAN_NODE_LOCK:
        proc = HUMAN_NODE_PROC
        HUMAN_NODE_PROC = None
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=2.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    subprocess.run(
        ['pkill', '-f', 'human_awareness_node'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    if ros_node is not None:
        with ros_node.lock:
            ros_node.human_info = None
            ros_node.human_state = None
            ros_node.human_status = 'NO_HUMAN'


# =====================================================================
# AUTO-RELOCALIZATION PROCESS MANAGER (360° SPIN CALIBRATION)
# =====================================================================
RELOCALIZE_STATE = {
    'active': False,
    'phase': 'idle',        # 'idle', 'starting', 'resetting', 'spinning', 'converging', 'completed', 'failed', 'cancelled'
    'progress': 0,          # 0 - 100
    'message': '',
    'cancel_requested': False
}
RELOCALIZE_LOCK = threading.Lock()
RELOCALIZE_THREAD = None


def _is_relocalize_converged(since_t):
    if ros_node is None:
        return False
    with ros_node.lock:
        cov_info = dict(ros_node.amcl_cov)
    return (
        cov_info.get('stamp', 0.0) > since_t
        and cov_info.get('sigma_xy', 99.0) <= 0.18
        and cov_info.get('sigma_yaw', 99.0) <= 0.14
    )


def _run_relocalize_sequence(mode='local'):
    """Sequence relokalisasi cepat: sebar partikel -> nomotion lock -> putar seperlunya -> langsung kunci."""
    global RELOCALIZE_STATE
    try:
        converged_early = False
        converged_nomotion = False

        if mode == 'global':
            # Phase 1: Reset partikel AMCL global
            with RELOCALIZE_LOCK:
                RELOCALIZE_STATE['phase'] = 'resetting'
                RELOCALIZE_STATE['progress'] = 10
                RELOCALIZE_STATE['message'] = 'Menyebarkan partikel AMCL ke seluruh ruangan...'

            if ros_node is not None:
                ros_node.request_global_localization()
            time.sleep(0.8)
        else:
            # Mode local: Pertahankan perkiraan posisi AMCL dengan sebaran sudut 360° (pi^2)
            # lalu cek penguncian diam (/request_nomotion_update) sebelum memutar robot
            with RELOCALIZE_LOCK:
                RELOCALIZE_STATE['phase'] = 'starting'
                RELOCALIZE_STATE['progress'] = 15
                RELOCALIZE_STATE['message'] = 'Mencocokkan scan LiDAR sekitar posisi AMCL (360°)...'
            if ros_node is not None:
                with ros_node.lock:
                    cur_pose = dict(ros_node.robot_pose)
                    has_amcl = (ros_node.last_amcl_time > 0.0)
                if has_amcl:
                    ros_node.send_initial_pose(
                        cur_pose.get('x', 0.0),
                        cur_pose.get('y', 0.0),
                        cur_pose.get('yaw', 0.0),
                        cov_xy=0.64,
                        cov_yaw=math.pi ** 2
                    )
            time.sleep(0.4)

            if ros_node is not None and hasattr(ros_node, 'request_nomotion_update'):
                prep_t = time.time()
                for _ in range(2):
                    with RELOCALIZE_LOCK:
                        if RELOCALIZE_STATE['cancel_requested']:
                            raise InterruptedError('Dibatalkan oleh pengguna')
                    ros_node.request_nomotion_update()
                    time.sleep(0.25)
                    if _is_relocalize_converged(prep_t + 0.05):
                        converged_nomotion = True
                        converged_early = True
                        break

        if not converged_nomotion:
            with RELOCALIZE_LOCK:
                if RELOCALIZE_STATE['cancel_requested']:
                    raise InterruptedError('Dibatalkan oleh pengguna')
                RELOCALIZE_STATE['phase'] = 'spinning'
                RELOCALIZE_STATE['progress'] = 25
                RELOCALIZE_STATE['message'] = 'Robot memutar pelan sampai AMCL mengunci posisi...'

            # Phase 2: Putar pelan, langsung berhenti seketika begitu AMCL konvergen
            spin_speed = 0.40
            spin_duration = 16.0  # detik batas maksimal (~1 putaran penuh)
            start_t = time.time()
            last_nomotion_t = start_t

            while (time.time() - start_t) < spin_duration:
                now_t = time.time()
                elapsed = now_t - start_t
                with RELOCALIZE_LOCK:
                    if RELOCALIZE_STATE['cancel_requested']:
                        raise InterruptedError('Dibatalkan oleh pengguna')
                    pct = int(25 + (elapsed / spin_duration) * 60)  # 25% s.d. 85%
                    RELOCALIZE_STATE['progress'] = min(pct, 85)
                    deg_done = int((elapsed / spin_duration) * 360)
                    RELOCALIZE_STATE['message'] = f'Mencocokkan dinding LiDAR ({deg_done}° / 360°)...'

                if ros_node is not None:
                    ros_node.send_cmd_vel(0.0, spin_speed)
                    if (now_t - last_nomotion_t) >= 0.65 and hasattr(ros_node, 'request_nomotion_update'):
                        ros_node.request_nomotion_update()
                        last_nomotion_t = now_t
                    if elapsed >= 0.8 and _is_relocalize_converged(start_t + 0.25):
                        converged_early = True
                        break
                time.sleep(0.1)

            # Phase 3: Hentikan robot
            if ros_node is not None:
                for _ in range(4):
                    ros_node.send_cmd_vel(0.0, 0.0)
                    time.sleep(0.04)

        # Phase 4: Konvergensi singkat
        with RELOCALIZE_LOCK:
            RELOCALIZE_STATE['phase'] = 'converging'
            RELOCALIZE_STATE['progress'] = 92
            RELOCALIZE_STATE['message'] = 'Mengunci koordinat posisi akhir AMCL...'

        time.sleep(0.15 if converged_nomotion else (0.35 if converged_early else 1.2))

        # Selesai
        cur_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        sigma_yaw_deg = None
        if ros_node is not None:
            with ros_node.lock:
                cur_pose = dict(ros_node.robot_pose)
                if ros_node.amcl_cov.get('stamp', 0.0) > 0.0:
                    sigma_yaw_deg = math.degrees(ros_node.amcl_cov.get('sigma_yaw', 0.0))

        yaw_deg = int(math.degrees(cur_pose.get('yaw', 0.0)))
        if converged_nomotion and sigma_yaw_deg is not None:
            cov_note = f' [kunci instan pindaian diam, sigma={sigma_yaw_deg:.1f}°]'
        elif converged_early and sigma_yaw_deg is not None:
            cov_note = f' [konvergen awal, sigma={sigma_yaw_deg:.1f}°]'
        else:
            cov_note = ''
        with RELOCALIZE_LOCK:
            RELOCALIZE_STATE['active'] = False
            RELOCALIZE_STATE['phase'] = 'completed'
            RELOCALIZE_STATE['progress'] = 100
            RELOCALIZE_STATE['message'] = (
                f'Relokalisasi AMCL berhasil{cov_note}! Robot terkunci di '
                f'X: {cur_pose.get("x", 0.0):.2f}m, Y: {cur_pose.get("y", 0.0):.2f}m ({yaw_deg}°)'
            )

    except InterruptedError:
        if ros_node is not None:
            ros_node.send_cmd_vel(0.0, 0.0)
        with RELOCALIZE_LOCK:
            RELOCALIZE_STATE['active'] = False
            RELOCALIZE_STATE['phase'] = 'cancelled'
            RELOCALIZE_STATE['progress'] = 0
            RELOCALIZE_STATE['message'] = 'Relokalisasi dibatalkan. Robot dihentikan.'
    except Exception as e:
        if ros_node is not None:
            ros_node.send_cmd_vel(0.0, 0.0)
        with RELOCALIZE_LOCK:
            RELOCALIZE_STATE['active'] = False
            RELOCALIZE_STATE['phase'] = 'failed'
            RELOCALIZE_STATE['progress'] = 0
            RELOCALIZE_STATE['message'] = f'Relokalisasi gagal: {str(e)}'


# --- ROUTES ---

@app.route('/')
def index():
    """Halaman utama SPA."""
    return render_template('index.html')


@app.route('/api/mapping/status')
def api_mapping_status():
    """Status real-time proses SLAM Mapping, metadata peta live, dan log."""
    active = is_slam_active()
    launched_by_dash = False
    with MAPPING_LOCK:
        launched_by_dash = (MAPPING_PROC is not None and MAPPING_PROC.poll() is None)
    pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    pose_source = 'NONE'
    has_live_map = False
    map_meta = None
    if ros_node is not None:
        with ros_node.lock:
            pose = dict(ros_node.robot_pose)
            pose_source = ros_node.pose_source
            has_live_map = ros_node.live_map_png is not None
            map_meta = dict(ros_node.live_map_meta) if ros_node.live_map_meta else None
    return jsonify({
        'active': active,
        'launched_by_dashboard': launched_by_dash,
        'has_live_map': has_live_map,
        'map_meta': map_meta,
        'pose': pose,
        'pose_source': pose_source,
        'active_map_file': ACTIVE_MAP_FILE,
        'available_maps': list_available_maps(),
        'logs': MAPPING_LOGS[-35:]
    })


@app.route('/api/mapping/start', methods=['POST'])
def api_mapping_start():
    """Jalankan ros2 launch amr_simulation real_mapping.launch.py di background."""
    global MAPPING_PROC, ACTIVE_MAP_FILE
    if is_slam_active():
        ACTIVE_MAP_FILE = 'live'
        return jsonify({
            'success': True,
            'message': 'SLAM Mapping sudah aktif! Mode peta dialihkan ke Live /map.'
        })

    # Matikan node navigasi (AMCL/Nav2) & sisa proses jika masih jalan agar tidak bentrok port serial LiDAR & Arduino
    stop_navigation_process()
    stop_arduino_process()
    time.sleep(0.8)

    setup_parts = get_ros_launch_prefix()
    setup_parts.append('exec ros2 launch amr_simulation real_mapping.launch.py')
    full_cmd = ' && '.join(setup_parts)

    try:
        with MAPPING_LOCK:
            MAPPING_LOGS.clear()
            _append_mapping_log('[START] Meluncurkan: ros2 launch amr_simulation real_mapping.launch.py ...')
            MAPPING_PROC = subprocess.Popen(
                ['/bin/bash', '-c', full_cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                preexec_fn=os.setsid
            )
            t = threading.Thread(target=_read_mapping_stdout, args=(MAPPING_PROC,), daemon=True)
            t.start()

        ACTIVE_MAP_FILE = 'live'
        if ros_node is not None:
            with ros_node.lock:
                ros_node.has_map_pose = False
        return jsonify({
            'success': True,
            'message': 'SLAM Mapping dimulai! Tunggu ~3-5 detik hingga LiDAR & SLAM Toolbox menampilkan peta.'
        })
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/mapping/stop', methods=['POST'])
def api_mapping_stop():
    """Hentikan proses SLAM Mapping."""
    if ros_node is not None:
        ros_node.send_cmd_vel(0.0, 0.0)
    stop_slam_process()
    return jsonify({
        'success': True,
        'message': 'Proses SLAM Mapping berhasil dihentikan.'
    })


@app.route('/api/arduino/status')
def api_arduino_status():
    """Status proses Arduino Bridge."""
    return jsonify({
        'active': is_arduino_active(),
        'ready': is_arduino_ready()
    })


@app.route('/api/arduino/start', methods=['POST'])
def api_arduino_start():
    """Jalankan arduino_bridge.py di background."""
    global ARDUINO_PROC
    if is_arduino_active():
        return jsonify({
            'success': True,
            'active': True,
            'ready': is_arduino_ready(),
            'message': 'Arduino Bridge sudah aktif!'
        })

    setup_parts = get_ros_launch_prefix()
    ws_roots = get_workspace_roots()

    arduino_script = None
    for wr in ws_roots:
        cand = os.path.join(wr, 'src', 'amr_simulation', 'scripts', 'arduino_bridge.py')
        if os.path.exists(cand):
            arduino_script = cand
            break

    if arduino_script:
        setup_parts.append(f'exec python3 "{arduino_script}"')
    else:
        setup_parts.append('exec ros2 run amr_simulation arduino_bridge.py')

    full_cmd = ' && '.join(setup_parts)

    try:
        with ARDUINO_LOCK:
            ARDUINO_PROC = subprocess.Popen(
                ['/bin/bash', '-c', full_cmd],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid
            )
        time.sleep(0.5)
        return jsonify({
            'success': True,
            'active': True,
            'ready': is_arduino_ready(),
            'message': 'Arduino Bridge berhasil dinyalakan! Menunggu verifikasi encoder...'
        })
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/arduino/stop', methods=['POST'])
def api_arduino_stop():
    """Hentikan proses Arduino Bridge."""
    if ros_node is not None:
        ros_node.send_cmd_vel(0.0, 0.0)
    stop_arduino_process()
    return jsonify({
        'success': True,
        'active': False,
        'message': 'Arduino Bridge berhasil dihentikan.'
    })


@app.route('/api/navigation/status')
def api_navigation_status():
    """Status real-time proses Nav2 Navigation."""
    return jsonify({
        'active': is_navigation_active(),
        'ready': is_navigation_ready(),
        'map_file': ACTIVE_MAP_FILE,
        'logs': NAVIGATION_LOGS[-35:]
    })


@app.route('/api/navigation/start', methods=['POST'])
def api_navigation_start():
    """Jalankan ros2 launch amr_simulation real_navigation.launch.py di background."""
    global NAVIGATION_PROC, NAVIGATION_READY
    if is_navigation_active():
        return jsonify({
            'success': True,
            'active': True,
            'ready': is_navigation_ready(),
            'message': 'Navigasi Nav2 sudah aktif!'
        })

    # Hentikan mapping, navigasi sisa, & bridge standalone jika aktif agar port serial LiDAR & Arduino dilepas
    stop_slam_process()
    stop_navigation_process()
    stop_arduino_process()
    time.sleep(0.8)

    setup_parts = get_ros_launch_prefix()
    ws_roots = get_workspace_roots()

    # Cari file peta aktif
    map_to_use = None
    if MAP_YAML_PATH and os.path.exists(MAP_YAML_PATH):
        map_to_use = MAP_YAML_PATH
    else:
        for wr in ws_roots:
            cand = os.path.join(wr, 'src', 'amr_simulation', 'maps', ACTIVE_MAP_FILE if ACTIVE_MAP_FILE != 'live' else 'peta_1b.yaml')
            if os.path.exists(cand):
                map_to_use = cand
                break
        if not map_to_use:
            for wr in ws_roots:
                cand = os.path.join(wr, 'src', 'amr_simulation', 'maps', 'peta_1b.yaml')
                if os.path.exists(cand):
                    map_to_use = cand
                    break

    map_arg = f'map:="{map_to_use}"' if map_to_use else ''
    setup_parts.append(f'exec ros2 launch amr_simulation real_navigation.launch.py {map_arg} use_sim_time:=False')
    full_cmd = ' && '.join(setup_parts)

    try:
        with NAVIGATION_LOCK:
            NAVIGATION_READY = False
            RUNTIME_CACHE['nav_ready'] = False
            NAVIGATION_LOGS.clear()
            _append_navigation_log(f'[START] Meluncurkan Navigasi dengan peta: {os.path.basename(map_to_use or "default")} ...')
            NAVIGATION_PROC = subprocess.Popen(
                ['/bin/bash', '-c', full_cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                preexec_fn=os.setsid
            )
            t = threading.Thread(target=_read_navigation_stdout, args=(NAVIGATION_PROC,), daemon=True)
            t.start()

        return jsonify({
            'success': True,
            'active': True,
            'message': f'Navigasi Nav2 berhasil dijalankan! Tunggu ~5-8 detik hingga sensor & AMCL siap.'
        })
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/navigation/stop', methods=['POST'])
def api_navigation_stop():
    """Hentikan proses Navigasi Nav2."""
    if ros_node is not None:
        ros_node.send_cmd_vel(0.0, 0.0)
    stop_navigation_process()
    return jsonify({
        'success': True,
        'active': False,
        'message': 'Proses Navigasi Nav2 berhasil dihentikan.'
    })


@app.route('/api/mapping/save', methods=['POST'])
def api_mapping_save():
    """Simpan peta OccupancyGrid dari topik /map langsung ke file .pgm dan .yaml (Anti-Timeout)."""
    global ACTIVE_MAP_FILE
    if ros_node is None:
        return jsonify({'success': False, 'error': 'ROS2 belum terhubung'}), 503

    data = request.get_json() or {}
    raw_name = str(data.get('map_name', '')).strip()
    set_active = bool(data.get('set_active', True))

    if raw_name.endswith('.yaml') or raw_name.endswith('.pgm'):
        raw_name = os.path.splitext(raw_name)[0]
    clean_name = re.sub(r'[^a-zA-Z0-9_\-]', '_', raw_name).strip('_')
    if not clean_name:
        clean_name = f'peta_slam_{datetime.now().strftime("%H%M%S")}'

    with ros_node.lock:
        msg = ros_node.latest_map_msg

    if msg is None or msg.info.width == 0 or msg.info.height == 0:
        return jsonify({
            'success': False,
            'error': 'Belum ada data peta dari topik /map. Pastikan SLAM Mapping sedang berjalan!'
        }), 400

    try:
        width = int(msg.info.width)
        height = int(msg.info.height)
        res = round(float(msg.info.resolution), 5)
        origin_x = round(float(msg.info.origin.position.x), 3)
        origin_y = round(float(msg.info.origin.position.y), 3)

        # Konversi data OccupancyGrid (-1: unknown, 0: free, 100: occupied) ke PGM P5 (0-255)
        arr = np.array(msg.data, dtype=np.int16).reshape((height, width))
        img_arr = np.full((height, width), 205, dtype=np.uint8)
        img_arr[arr == 0] = 254
        img_arr[arr >= 50] = 0
        mask_mid = (arr > 0) & (arr < 50)
        if np.any(mask_mid):
            img_arr[mask_mid] = (254 - (arr[mask_mid] * 254 // 100)).astype(np.uint8)
        # Flip vertikal agar baris 0 berada di atas sesuai standar PGM ROS map_server
        img_arr = np.flipud(img_arr)

        pgm_header = f"P5\n{width} {height}\n255\n".encode('ascii')
        pgm_bytes = pgm_header + img_arr.tobytes()

        yaml_content = (
            f"image: {clean_name}.pgm\n"
            f"mode: trinary\n"
            f"resolution: {res}\n"
            f"origin: [{origin_x}, {origin_y}, 0]\n"
            f"negate: 0\n"
            f"occupied_thresh: 0.65\n"
            f"free_thresh: 0.25\n"
        )

        target_dirs = get_maps_directories()
        if not target_dirs:
            fallback_dir = os.path.join(get_workspace_roots()[0], 'src', 'amr_simulation', 'maps')
            os.makedirs(fallback_dir, exist_ok=True)
            target_dirs = [fallback_dir]

        saved_paths = []
        for d in target_dirs:
            try:
                os.makedirs(d, exist_ok=True)
                pgm_path = os.path.join(d, f"{clean_name}.pgm")
                yaml_path = os.path.join(d, f"{clean_name}.yaml")
                with open(pgm_path, 'wb') as pf:
                    pf.write(pgm_bytes)
                with open(yaml_path, 'w') as yf:
                    yf.write(yaml_content)
                saved_paths.append(yaml_path)
            except Exception as e:
                print(f'[WARN] Gagal menyimpan peta ke {d}: {e}')

        if not saved_paths:
            return jsonify({'success': False, 'error': 'Gagal menulis file peta ke disk'}), 500

        yaml_filename = f"{clean_name}.yaml"
        _append_mapping_log(f'[SAVED] Peta berhasil disimpan: {yaml_filename} ({width}x{height} px)')

        with CONFIG_LOCK:
            mc = _ensure_map_config(yaml_filename)
            if set_active:
                if not is_slam_active():
                    apply_mode_profile('real', custom_map_file=yaml_filename, save=True)
                else:
                    if 'profiles' in waypoints_config and 'real' in waypoints_config['profiles']:
                        waypoints_config['profiles']['real']['map_file'] = yaml_filename
                    _sync_active_map_to_profile('real')
                    save_waypoints_config()
            else:
                save_waypoints_config()

        return jsonify({
            'success': True,
            'map_file': yaml_filename,
            'width': width,
            'height': height,
            'resolution': res,
            'origin': [origin_x, origin_y, 0.0],
            'saved_paths': saved_paths,
            'available_maps': list_available_maps(),
            'points': _copy_points(mc.get('predefined_points', [])),
            'home': _copy_home(mc.get('home_position')),
            'message': f'Peta "{yaml_filename}" ({width}×{height} px) berhasil disimpan!'
        })
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/status')
def api_status():
    """Status AMR real-time (posisi, delivery status, human status, mode)."""
    if ros_node is None:
        return jsonify({'error': 'ROS2 belum terhubung'}), 503
    
    try:
        with ros_node.lock:
            odom = getattr(ros_node, 'odom_speed', {'linear': 0.0, 'angular': 0.0})
            cmd = ros_node.cmd_vel_current
            active_speed = odom if (abs(odom.get('linear', 0.0)) > 0.001 or abs(odom.get('angular', 0.0)) > 0.001) else cmd
            # --- Status human awareness (dengan deteksi node mati / data basi) ---
            HUMAN_STALE_SEC = 5.0
            now_h = time.time()
            info_fresh = (ros_node.human_info is not None and
                          now_h - ros_node.last_human_info_time <= HUMAN_STALE_SEC)
            status_fresh = (ros_node.last_human_status_time > 0 and
                            now_h - ros_node.last_human_status_time <= HUMAN_STALE_SEC)
            state_fresh = (ros_node.last_human_state_time > 0 and
                           now_h - ros_node.last_human_state_time <= HUMAN_STALE_SEC)
            if info_fresh:
                # Sumber utama: state FSM dari /human_info. NO_HUMAN hanya jika FSM sudah
                # NORMAL dan tidak ada orang (selama FSM masih REDUCED_SPEED/SAFE_STOP
                # karena debounce, itu yang ditampilkan).
                human_info = ros_node.human_info
                human_status = human_info.get('state', 'NORMAL')
                if human_status == 'NORMAL' and human_info.get('persons', 0) == 0:
                    human_status = 'NO_HUMAN'
            elif status_fresh:
                human_info = None
                human_status = ros_node.human_status
            elif state_fresh:
                human_info = None
                st = ros_node.human_state
                human_status = 'NO_HUMAN' if st == 'NORMAL' else st
            else:
                human_info = None
                human_status = 'NODE_OFFLINE'

            return jsonify({
                'pose': ros_node.robot_pose,
                'pose_source': ros_node.pose_source,
                'delivery': ros_node.delivery_status,
                'human_status': human_status,
                'human_info': human_info,
                'cmd_vel': cmd,
                'odom_vel': odom,
                'speed': active_speed,
                'mode': waypoints_config.get('operation_mode', 'real'),
                'map_file': ACTIVE_MAP_FILE,
                'has_live_map': ros_node.live_map_png is not None,
                'nav_path': getattr(ros_node, 'nav_path', []),
                'nav_logs': list(NAVIGATION_LOGS[-50:]),
                'arduino_active': is_arduino_active(),
                'arduino_ready': is_arduino_ready(),
                'nav_active': is_navigation_active(),
                'nav_ready': is_navigation_ready(),
                'camera_active': is_camera_active(),
                'camera_ready': is_camera_ready(),
                'human_node_active': is_human_node_active(),
                'human_node_ready': is_human_node_ready(),
                'voice': get_voice_telemetry_status(),
                'uptime': get_system_uptime_seconds(),
                'connected': True,
                'timestamp': time.time()
            })
    except Exception as e:
        return jsonify({
            'error': str(e),
            'connected': True,
            'arduino_active': is_arduino_active(),
            'camera_active': is_camera_active(),
            'timestamp': time.time()
        }), 200


@app.route('/api/map')
def api_map():
    """Serve gambar peta sebagai PNG (dari topik /map live atau file PGM statis)."""
    force_live = request.args.get('live') == '1'
    # 1. Jika mode peta adalah 'live' (atau diminta ?live=1) dan data /map tersedia, kirim langsung
    if (force_live or ACTIVE_MAP_FILE == 'live') and ros_node is not None:
        with ros_node.lock:
            live_png = ros_node.live_map_png
        if live_png:
            resp = send_file(BytesIO(live_png), mimetype='image/png')
            resp.headers['Cache-Control'] = 'no-store, no-cache, must-revalidate, max-age=0'
            return resp
        if force_live:
            return jsonify({'error': 'Topik /map live belum tersedia'}), 404

    # 2. Fallback ke file PGM statis
    if not MAP_PGM_PATH or not os.path.exists(MAP_PGM_PATH):
        # Jika file tidak ada tapi ada live map, gunakan live map
        if ros_node is not None:
            with ros_node.lock:
                live_png = ros_node.live_map_png
            if live_png:
                resp = send_file(BytesIO(live_png), mimetype='image/png')
                resp.headers['Cache-Control'] = 'no-store'
                return resp
        return jsonify({'error': 'File peta tidak ditemukan'}), 404
    
    if HAS_PIL:
        img = PILImage.open(MAP_PGM_PATH)
        buf = BytesIO()
        img.save(buf, format='PNG')
        buf.seek(0)
        resp = send_file(buf, mimetype='image/png')
    else:
        resp = send_file(MAP_PGM_PATH, mimetype='image/x-portable-graymap')
    resp.headers['Cache-Control'] = 'no-store, no-cache, must-revalidate, max-age=0'
    return resp


@app.route('/api/map/metadata')
def api_map_metadata():
    """Metadata peta (resolution, origin, size, mode, map_file)."""
    force_live = request.args.get('live') == '1'
    if (force_live or ACTIVE_MAP_FILE == 'live') and ros_node is not None:
        with ros_node.lock:
            live_meta = ros_node.live_map_meta
        if live_meta:
            meta = dict(live_meta)
            meta['map_file'] = 'live'
            meta['source'] = 'live_slam'
            meta['mode'] = waypoints_config.get('operation_mode', 'real')
            return jsonify(meta)
        if force_live:
            return jsonify({'error': 'Metadata /map live belum tersedia'}), 404

    metadata = dict(MAP_METADATA)
    if MAP_PGM_PATH and os.path.exists(MAP_PGM_PATH) and HAS_PIL:
        img = PILImage.open(MAP_PGM_PATH)
        metadata['width'] = img.size[0]
        metadata['height'] = img.size[1]
    metadata['map_file'] = ACTIVE_MAP_FILE
    metadata['mode'] = waypoints_config.get('operation_mode', 'real')
    return jsonify(metadata)


@app.route('/api/mode', methods=['GET', 'POST'])
def api_mode():
    """Get atau ganti file peta aktif beserta konfigurasi titik & setting robot."""
    if request.method == 'GET':
        with CONFIG_LOCK:
            if _prune_orphan_map_configs():
                apply_mode_profile('real', save=True)
            has_live = False
            if ros_node is not None:
                with ros_node.lock:
                    has_live = ros_node.live_map_png is not None
            return jsonify({
                'mode': 'real',
                'map_file': ACTIVE_MAP_FILE,
                'available_maps': list_available_maps(),
                'has_live_map': has_live,
                'home': _copy_home(waypoints_config.get('home_position')),
                'points': _copy_points(waypoints_config.get('predefined_points', [])),
                'settings': copy.deepcopy(waypoints_config.get('settings', {}))
            })

    data = request.get_json() or {}
    new_map = data.get('map_file')
    apply_mode_profile('real', custom_map_file=new_map, save=True)
    with CONFIG_LOCK:
        return jsonify({
            'success': True,
            'mode': 'real',
            'map_file': ACTIVE_MAP_FILE,
            'available_maps': list_available_maps(),
            'home': _copy_home(waypoints_config.get('home_position')),
            'points': _copy_points(waypoints_config.get('predefined_points', [])),
            'settings': copy.deepcopy(waypoints_config.get('settings', {})),
            'message': f'Peta aktif berhasil diubah ke {ACTIVE_MAP_FILE}'
        })


@app.route('/api/maps/delete', methods=['POST'])
def api_delete_map():
    """Hapus file peta (.yaml & .pgm) beserta seluruh waypoint & home khusus peta tersebut."""
    data = request.get_json() or {}
    res = delete_map_by_name(data.get('map_file'))
    status = int(res.pop('status', 200 if res.get('success') else 400))
    return jsonify(res), status


def _nudge_amcl_nomotion():
    """Picu 2x /request_nomotion_update non-blocking agar AMCL segera mengunci pose setelah /initialpose."""
    if ros_node is None or not hasattr(ros_node, 'request_nomotion_update'):
        return
    for delay in (0.2, 0.35):
        time.sleep(delay)
        if ros_node is None:
            return
        ros_node.request_nomotion_update()


@app.route('/api/initialpose', methods=['POST'])
def api_initialpose():
    """Set posisi awal robot (/initialpose untuk AMCL) dan opsional simpan sebagai Home peta aktif."""
    if ros_node is None:
        return jsonify({'error': 'ROS2 belum terhubung'}), 503
    data = request.get_json() or {}
    x = float(data.get('x', 0.0))
    y = float(data.get('y', 0.0))
    yaw = float(data.get('yaw', 0.0))
    set_as_home = bool(data.get('set_as_home', False))

    ros_node.send_initial_pose(x, y, yaw)
    threading.Thread(target=_nudge_amcl_nomotion, daemon=True).start()
    _append_navigation_log(f'[AMCL] Initial Pose dikirim: X={x:.2f}m, Y={y:.2f}m, Yaw={math.degrees(yaw):.1f}°{" (disimpan sebagai Home)" if set_as_home else ""}')

    if set_as_home:
        home_obj = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3)}
        with CONFIG_LOCK:
            mc = _ensure_map_config(_get_active_map_key())
            mc['home_position'] = dict(home_obj)
            _sync_active_map_to_profile()
            save_waypoints_config()
        ros_node.send_control('reload_config')

    return jsonify({
        'success': True,
        'pose': {'x': x, 'y': y, 'yaw': yaw},
        'set_as_home': set_as_home,
        'map_file': ACTIVE_MAP_FILE,
        'message': f'Initial Pose ({x:.2f}, {y:.2f}) dikirim ke AMCL'
    })


@app.route('/api/relocalize/status')
def api_relocalize_status():
    """Status proses relokalisasi AMCL saat ini."""
    with RELOCALIZE_LOCK:
        st = dict(RELOCALIZE_STATE)
    if ros_node is not None:
        with ros_node.lock:
            st['delivery_status'] = ros_node.delivery_status.get('status', 'idle')
    return jsonify(st)


@app.route('/api/relocalize/start', methods=['POST'])
def api_relocalize_start():
    """Mulai proses relokalisasi otomatis cepat (saat idle maupun saat misi sedang Pause)."""
    global RELOCALIZE_THREAD
    if not is_navigation_active():
        return jsonify({
            'success': False,
            'error': 'Navigasi Nav2 / AMCL belum aktif! Nyalakan Navigasi terlebih dahulu.'
        }), 400

    if not is_arduino_active():
        return jsonify({
            'success': False,
            'error': 'Arduino Bridge belum aktif! Nyalakan Arduino Bridge agar motor dapat berputar.'
        }), 400

    d_status = 'idle'
    if ros_node is not None:
        with ros_node.lock:
            d_status = ros_node.delivery_status.get('status', 'idle')
            if d_status == 'running':
                return jsonify({
                    'success': False,
                    'error': 'Jeda (Pause) atau batalkan misi pengantaran terlebih dahulu sebelum melakukan relokalisasi!'
                }), 400

    data = request.get_json(silent=True) or {}
    reloc_mode = data.get('mode', 'local')
    if reloc_mode not in ('local', 'global'):
        reloc_mode = 'local'

    with RELOCALIZE_LOCK:
        if RELOCALIZE_STATE['active']:
            return jsonify({
                'success': False,
                'error': 'Proses relokalisasi sudah sedang berjalan!'
            }), 400
        RELOCALIZE_STATE['active'] = True
        RELOCALIZE_STATE['cancel_requested'] = False
        RELOCALIZE_STATE['phase'] = 'starting'
        RELOCALIZE_STATE['progress'] = 5
        RELOCALIZE_STATE['was_paused'] = (d_status == 'paused')
        RELOCALIZE_STATE['message'] = f'Memulai proses relokalisasi AMCL (mode: {reloc_mode})...'

    RELOCALIZE_THREAD = threading.Thread(target=_run_relocalize_sequence, args=(reloc_mode,), daemon=True)
    RELOCALIZE_THREAD.start()

    mode_label = 'Kalibrasi Cepat Posisi Saat Ini' if reloc_mode == 'local' else 'Pencarian Global'
    return jsonify({
        'success': True,
        'was_paused': (d_status == 'paused'),
        'message': f'Relokalisasi AMCL ({mode_label}) dimulai! Otomatis berhenti begitu AMCL mengunci posisi.'
    })


@app.route('/api/relocalize/cancel', methods=['POST'])
def api_relocalize_cancel():
    """Batalkan proses relokalisasi dan hentikan robot segera."""
    with RELOCALIZE_LOCK:
        RELOCALIZE_STATE['cancel_requested'] = True
    if ros_node is not None:
        ros_node.send_cmd_vel(0.0, 0.0)
    return jsonify({
        'success': True,
        'message': 'Perintah pembatalan relokalisasi telah dikirim.'
    })


@app.route('/api/delivery/start', methods=['POST'])
def api_delivery_start():
    """Mulai misi delivery dengan daftar task."""
    if ros_node is None:
        return jsonify({'error': 'ROS2 belum terhubung'}), 503
    
    data = request.get_json()
    tasks = data.get('tasks', [])
    
    if not tasks:
        return jsonify({'error': 'Daftar task kosong'}), 400
    
    sent = ros_node.send_delivery_tasks(tasks)
    if not sent:
        return jsonify({
            'error': 'Node waypoint_manager tidak merespons setelah auto-restart. Cek log navigasi.',
            'success': False
        }), 503
    _append_navigation_log(f'[DISPATCH] Memulai eksekusi misi ({len(tasks)} task dikirim ke waypoint_manager).')
    for idx, t in enumerate(tasks):
        pk = t.get('pickup')
        dl = t.get('delivery') or t.get('destination') or {}
        if pk:
            _append_navigation_log(f'   - Task {idx+1}: [{pk.get("name","Pickup")}] ({pk.get("x",0):.2f}, {pk.get("y",0):.2f}) → [{dl.get("name","Delivery")}] ({dl.get("x",0):.2f}, {dl.get("y",0):.2f})')
        else:
            _append_navigation_log(f'   - Task {idx+1} [DIRECT / SEKALI ANTAR]: Langsung menuju [{dl.get("name","Tujuan")}] ({dl.get("x",0):.2f}, {dl.get("y",0):.2f})')
    return jsonify({'message': f'Misi dikirim: {len(tasks)} task', 'success': True})


@app.route('/api/delivery/control', methods=['POST'])
def api_delivery_control():
    """Kontrol misi: cancel, pause, resume, skip."""
    if ros_node is None:
        return jsonify({'error': 'ROS2 belum terhubung'}), 503
    
    data = request.get_json()
    command = data.get('command', '')
    
    if command not in ('cancel', 'pause', 'resume', 'skip', 'confirm_pickup', 'confirm_delivery', 'reload_config'):
        return jsonify({'error': f'Perintah tidak valid: {command}'}), 400
    
    ros_node.send_control(command)
    _append_navigation_log(f'[DISPATCH] Perintah operator: {command.upper()}')
    return jsonify({'message': f'Perintah [{command}] terkirim', 'success': True})


@app.route('/api/cmd_vel', methods=['POST'])
def api_cmd_vel():
    """Kirim velocity manual dari joystick."""
    if ros_node is None:
        return jsonify({'error': 'ROS2 belum terhubung'}), 503
    
    data = request.get_json()
    linear = data.get('linear', 0.0)
    angular = data.get('angular', 0.0)
    
    # Clamp values
    max_lin = waypoints_config.get('settings', {}).get('max_linear_speed', 0.7)
    max_ang = waypoints_config.get('settings', {}).get('max_angular_speed', 0.9)
    linear = max(-max_lin, min(max_lin, linear))
    angular = max(-max_ang, min(max_ang, angular))
    
    ros_node.send_cmd_vel(linear, angular)
    return jsonify({'success': True})


@app.route('/api/history')
def api_history():
    """Riwayat delivery dari database."""
    try:
        conn = sqlite3.connect(DB_PATH)
        conn.row_factory = sqlite3.Row
        c = conn.cursor()
        c.execute('''SELECT * FROM delivery_history 
                      ORDER BY timestamp DESC LIMIT 100''')
        rows = [dict(r) for r in c.fetchall()]
        conn.close()
        return jsonify(rows)
    except Exception as e:
        return jsonify({'error': str(e)}), 500


@app.route('/api/history/clear', methods=['POST'])
def api_history_clear():
    """Hapus semua riwayat delivery."""
    try:
        conn = sqlite3.connect(DB_PATH)
        conn.execute('DELETE FROM delivery_history')
        conn.commit()
        conn.close()
        return jsonify({'success': True, 'message': 'Riwayat dihapus'})
    except Exception as e:
        return jsonify({'error': str(e)}), 500


@app.route('/api/saved_points')
def api_saved_points():
    """Daftar titik predefined + custom untuk peta aktif (atau map_file tertentu)."""
    with CONFIG_LOCK:
        if _prune_orphan_map_configs():
            apply_mode_profile('real', save=True)
        req_map = _normalize_map_key(request.args.get('map_file'))
        active_key = _get_active_map_key()
        target_key = req_map or active_key
        mc = waypoints_config.get('map_configs', {}).get(target_key)
        if isinstance(mc, dict):
            points = _copy_points(mc.get('predefined_points', []))
            home = _copy_home(mc.get('home_position'))
        elif target_key == active_key:
            points = _copy_points(waypoints_config.get('predefined_points', []))
            home = _copy_home(waypoints_config.get('home_position'))
        else:
            points = []
            home = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        return jsonify({
            'points': points,
            'home': home,
            'mode': 'real',
            'map_file': target_key,
            'active_map_file': ACTIVE_MAP_FILE,
        })


@app.route('/api/saved_points', methods=['POST'])
def api_save_point():
    """Simpan titik baru ke konfigurasi peta aktif (per-peta)."""
    data = request.get_json() or {}
    point = {
        'name': str(data.get('name', 'Unnamed')).strip() or 'Unnamed',
        'x': round(float(data.get('x', 0)), 3),
        'y': round(float(data.get('y', 0)), 3),
        'type': data.get('type', 'pickup'),
        'description': data.get('description', '')
    }
    if 'yaw' in data and data.get('yaw') is not None:
        point['yaw'] = round(float(data.get('yaw', 0.0)), 3)

    with CONFIG_LOCK:
        active_key = _get_active_map_key()
        target_key = _normalize_map_key(data.get('map_file')) or active_key
        mc = _ensure_map_config(target_key)
        pts = mc['predefined_points']
        existing_idx = next((i for i, p in enumerate(pts) if p.get('name') == point['name']), None)
        if existing_idx is not None:
            pts[existing_idx] = point
        else:
            pts.append(point)
        if target_key == active_key:
            _sync_active_map_to_profile()
        save_waypoints_config()
        res_points = _copy_points(pts)

    return jsonify({
        'success': True,
        'point': point,
        'map_file': target_key,
        'points': res_points,
        'available_maps': list_available_maps(),
    })


@app.route('/api/saved_points/delete', methods=['POST'])
def api_delete_point():
    """Hapus titik dari konfigurasi peta aktif (per-peta)."""
    data = request.get_json() or {}
    name = data.get('name', '')

    with CONFIG_LOCK:
        active_key = _get_active_map_key()
        target_key = _normalize_map_key(data.get('map_file')) or active_key
        mc = _ensure_map_config(target_key)
        mc['predefined_points'] = [p for p in mc['predefined_points'] if p.get('name') != name]
        if target_key == active_key:
            _sync_active_map_to_profile()
        save_waypoints_config()
        res_points = _copy_points(mc['predefined_points'])

    return jsonify({
        'success': True,
        'map_file': target_key,
        'points': res_points,
        'available_maps': list_available_maps(),
    })


@app.route('/api/settings')
def api_get_settings():
    """Get pengaturan."""
    return jsonify(waypoints_config.get('settings', {}))


@app.route('/api/settings', methods=['POST'])
def api_set_settings():
    """Update pengaturan robot."""
    data = request.get_json()
    if 'settings' not in waypoints_config:
        waypoints_config['settings'] = {}
    waypoints_config['settings'].update(data)
    
    if 'profiles' in waypoints_config and 'real' in waypoints_config['profiles']:
        if 'settings' not in waypoints_config['profiles']['real']:
            waypoints_config['profiles']['real']['settings'] = {}
        waypoints_config['profiles']['real']['settings'].update(data)
    
    save_waypoints_config()
    if ros_node is not None:
        ros_node.send_control('reload_config')
    return jsonify({'success': True, 'settings': waypoints_config['settings']})


@app.route('/api/tts')
def api_tts():
    """Endpoint Google Translate Text-To-Speech (suara alami) dengan caching lokal offline."""
    text = request.args.get('text', '').strip()
    if not text:
        return jsonify({'error': 'Parameter text tidak boleh kosong'}), 400

    if len(text) > 300:
        text = text[:300]

    # Hash nama file untuk caching lokal
    text_hash = hashlib.md5(text.encode('utf-8')).hexdigest()
    cache_file = os.path.join(AUDIO_CACHE_DIR, f'{text_hash}.mp3')

    # Jika file sudah ada di cache lokal, kirim langsung
    if os.path.exists(cache_file) and os.path.getsize(cache_file) > 0:
        return send_file(cache_file, mimetype='audio/mpeg')

    # Unduh dari Google Translate TTS jika belum ada di cache
    try:
        url = 'https://translate.google.com/translate_tts?ie=UTF-8&tl=id&client=tw-ob&q=' + urllib.parse.quote(text)
        req = urllib.request.Request(
            url,
            headers={'User-Agent': 'Mozilla/5.0 (Windows NT 10.0; Win64; x64)'}
        )
        with urllib.request.urlopen(req, timeout=5) as resp:
            audio_bytes = resp.read()
            with open(cache_file, 'wb') as f:
                f.write(audio_bytes)
            return Response(audio_bytes, mimetype='audio/mpeg')
    except Exception as e:
        print(f'[WARN] Gagal mengunduh audio Google TTS: {e}')
        return jsonify({'error': str(e)}), 500


# =====================================================================
# BLUETOOTH SPEAKER & ROBOT VOICE CONTROL API
# =====================================================================
DEFAULT_VOICE_CONFIG = {
    "target_mac": "0E:21:D5:E9:AB:5F",
    "target_name": "Acome A1",
    "auto_reconnect": True,
    "reconnect_interval_s": 5,
    "keepalive_interval_s": 25,
    "obstacle_voice_delay_s": 5,
    "obstacle_voice_repeat_s": 20,
    "obstacle_phrase": "Permisi, saya mau lewat. Mohon beri jalan.",
    "arrival_phrase": "Deliver tiba. silakan ambil barang.",
    "pickup_phrase": "Pickup tiba. silakan muat barang.",
    "home_phrase": "Misi selesai. Robot telah di titik awal."
}


def get_voice_config_paths():
    """Daftar lokasi file voice_config.json di workspace dan home."""
    paths = []
    for wr in get_workspace_roots():
        paths.append(os.path.join(wr, 'src', 'amr_simulation', 'config', 'voice_config.json'))
    paths.append(os.path.expanduser('~/.config/amr_voice/voice_config.json'))
    return paths


def load_voice_config():
    """Muat konfigurasi suara dari file JSON tanpa dependensi package luar."""
    cfg = dict(DEFAULT_VOICE_CONFIG)
    for p in get_voice_config_paths():
        if os.path.isfile(p):
            try:
                with open(p, 'r') as f:
                    cfg.update(json.load(f))
                break
            except Exception:
                pass
    return cfg


def save_voice_config(config_dict):
    """Simpan konfigurasi suara ke file JSON lokal."""
    for p in get_voice_config_paths():
        try:
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p, 'w') as f:
                json.dump(config_dict, f, indent=2)
            return True
        except Exception:
            pass
    return False


def get_pulse_env():
    """Environment untuk berkomunikasi dengan PulseAudio user jetson (UID 1000)."""
    env = dict(os.environ)
    for uid in ['1000', '1001']:
        user_run = f'/run/user/{uid}'
        pulse_sock = f'{user_run}/pulse/native'
        if os.path.exists(pulse_sock):
            env['XDG_RUNTIME_DIR'] = user_run
            env['PULSE_SERVER'] = f'unix:{pulse_sock}'
            break
    if 'USER' not in env:
        env['USER'] = 'jetson'
    if 'HOME' not in env:
        env['HOME'] = '/home/jetson'
    return env


def check_pulseaudio_status():
    """Cek status PulseAudio dan apakah Bluetooth Sink terdeteksi."""
    info = {
        'pulseaudio_running': False,
        'default_sink': '',
        'has_bluetooth_sink': False,
        'bluetooth_sinks': []
    }
    env = get_pulse_env()
    try:
        res = subprocess.run(['pactl', 'list', 'sinks', 'short'],
                             env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=2)
        if res.returncode == 0:
            info['pulseaudio_running'] = True
            for line in res.stdout.strip().splitlines():
                parts = line.split('\t')
                sink_name = parts[1] if len(parts) > 1 else parts[0]
                if 'bluez' in sink_name.lower():
                    info['has_bluetooth_sink'] = True
                    info['bluetooth_sinks'].append(sink_name)

        res_info = subprocess.run(['pactl', 'info'],
                                  env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=2)
        if res_info.returncode == 0:
            for line in res_info.stdout.splitlines():
                if 'Default Sink:' in line:
                    info['default_sink'] = line.split('Default Sink:')[-1].strip()
    except Exception:
        pass
    return info


def is_bluetooth_device_connected(mac_address):
    """Cek apakah perangkat MAC tertentu terkoneksi di BlueZ / PulseAudio."""
    if not mac_address:
        return False
    try:
        res = subprocess.run(['bluetoothctl', 'info', mac_address],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=2)
        if res.returncode == 0 and 'Connected: yes' in res.stdout:
            return True
    except Exception:
        pass
    mac_clean = mac_address.replace(':', '_').lower()
    pa_status = check_pulseaudio_status()
    for s in pa_status['bluetooth_sinks']:
        if mac_clean in s.lower():
            return True
    return False


_last_bt_check_time = 0.0
_last_bt_ensure_time = 0.0
_last_bt_fallback_ka_time = 0.0
_cached_bt_status = {'connected': False, 'target_mac': '', 'target_name': ''}


def get_voice_telemetry_status():
    """Dapatkan status Bluetooth riil untuk telemetri dashboard (akurat & realtime)."""
    global _last_bt_check_time, _last_bt_ensure_time, _last_bt_fallback_ka_time, _cached_bt_status
    now = time.time()
    # Jika ada update dari topic /robot_voice/status dalam 3 detik terakhir, gunakan itu
    if ros_node and hasattr(ros_node, 'last_voice_status_time') and (now - getattr(ros_node, 'last_voice_status_time', 0) < 3.0):
        return ros_node.voice_status

    # Pastikan node watchdog berjalan jika belum ada update ROS 2
    if now - _last_bt_ensure_time > 15.0:
        _last_bt_ensure_time = now
        ensure_voice_node_running()

    # Jika tidak ada update ROS 2 node, periksa status fisik BlueZ langsung setiap 2.5 detik
    if now - _last_bt_check_time > 2.5:
        _last_bt_check_time = now
        try:
            cfg = load_voice_config()
            target_mac = cfg.get('target_mac', '0E:21:D5:E9:AB:5F')
            target_name = cfg.get('target_name', 'Acome A1')
            conn = is_bluetooth_device_connected(target_mac)
            _cached_bt_status = {
                'connected': conn,
                'target_mac': target_mac,
                'target_name': target_name
            }
            # Fallback keep-alive langsung dari app.py jika node ROS 2 sedang tidak mengirim status
            if conn and (now - _last_bt_fallback_ka_time >= 25.0):
                _last_bt_fallback_ka_time = now
                def _run_ka():
                    for wr in get_workspace_roots():
                        script = os.path.join(wr, 'src', 'amr_simulation', 'scripts', 'test_robot_voice.py')
                        if os.path.exists(script):
                            try:
                                subprocess.run(['python3', script, '--keepalive'],
                                               env=get_pulse_env(),
                                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=4)
                            except Exception:
                                pass
                            break
                threading.Thread(target=_run_ka, daemon=True).start()
        except Exception:
            pass
    return _cached_bt_status


def ensure_voice_node_running():
    """Pastikan node test_robot_voice.py --node berjalan di latar belakang."""
    try:
        res = subprocess.run(['pgrep', '-f', 'test_robot_voice.py.*--node'],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        if res.stdout.strip():
            return True
        for wr in get_workspace_roots():
            script = os.path.join(wr, 'src', 'amr_simulation', 'scripts', 'test_robot_voice.py')
            if os.path.exists(script):
                subprocess.Popen(['python3', script, '--node'],
                                 env=get_pulse_env(),
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 preexec_fn=os.setsid)
                return True
    except Exception:
        pass
    return False


def play_voice_in_background(mode, text):
    """Putar suara langsung di speaker hardware Jetson di background thread."""
    def _worker():
        try:
            ws_roots = get_workspace_roots()
            script_cand = None
            for wr in ws_roots:
                c = os.path.join(wr, 'src', 'amr_simulation', 'scripts', 'test_robot_voice.py')
                if os.path.exists(c):
                    script_cand = c
                    break
            if script_cand:
                if text == 'chime' or mode == 'chime':
                    cmd = ['python3', script_cand, '--chime']
                elif text in ('arrival', 'pickup', 'obstacle'):
                    cmd = ['python3', script_cand, f'--{text}']
                elif mode == 'say':
                    cmd = ['python3', script_cand, '--say', text]
                else:
                    cmd = ['python3', script_cand, '--say', text]
                res = subprocess.run(cmd, env=get_pulse_env(),
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=20)
                if res.returncode != 0:
                    print(f"[WARN] test_robot_voice returned {res.returncode}: {res.stderr.strip()}")
        except Exception as e:
            print(f"[WARN] Gagal putar suara fisik di app.py: {e}")

    threading.Thread(target=_worker, daemon=True).start()


@app.route('/api/bluetooth/status', methods=['GET'])
def api_bluetooth_status():
    """Dapatkan status koneksi Bluetooth Speaker & Konfigurasi Suara."""
    try:
        ensure_voice_node_running()
        cfg = load_voice_config()
        target_mac = cfg.get('target_mac', '')
        connected = is_bluetooth_device_connected(target_mac)
        pa_status = check_pulseaudio_status()
        return jsonify({
            'success': True,
            'connected': connected,
            'target_mac': target_mac,
            'target_name': cfg.get('target_name', 'Bluetooth Speaker'),
            'auto_reconnect': cfg.get('auto_reconnect', True),
            'obstacle_voice_delay_s': cfg.get('obstacle_voice_delay_s', 10),
            'obstacle_phrase': cfg.get('obstacle_phrase', 'Permisi, robot mau lewat.'),
            'pulseaudio_running': pa_status.get('pulseaudio_running', False),
            'default_sink': pa_status.get('default_sink', ''),
            'bluetooth_sinks': pa_status.get('bluetooth_sinks', [])
        })
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/bluetooth/scan', methods=['POST'])
def api_bluetooth_scan():
    """Scan perangkat Bluetooth terdekat selama 4 detik."""
    try:
        # Jalankan scan bluetooth
        subprocess.run(['bluetoothctl', '--timeout', '4', 'scan', 'on'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        res = subprocess.run(['bluetoothctl', 'devices'],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=3)
        devices = []
        if res.returncode == 0:
            for line in res.stdout.strip().splitlines():
                parts = line.split(' ', 2)
                if len(parts) >= 3 and parts[0] == 'Device':
                    mac = parts[1]
                    name = parts[2]
                    devices.append({'mac': mac, 'name': name})
        return jsonify({'success': True, 'devices': devices})
    except Exception as e:
        return jsonify({'success': False, 'error': str(e), 'devices': []}), 500


@app.route('/api/bluetooth/connect', methods=['POST'])
def api_bluetooth_connect():
    """Hubungkan Jetson ke speaker Bluetooth berdasarkan MAC."""
    data = request.json or {}
    mac = data.get('mac', '').strip()
    name = data.get('name', 'Speaker Bluetooth').strip()
    if not mac:
        return jsonify({'success': False, 'error': 'MAC address harus diisi'}), 400

    try:
        subprocess.run(['bluetoothctl', 'trust', mac], timeout=3)
        res = subprocess.run(['bluetoothctl', 'connect', mac],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=6)
        output = res.stdout.strip()
        success = ('Connection successful' in output or 'Connected: yes' in output or is_bluetooth_device_connected(mac))

        cfg = load_voice_config()
        cfg['target_mac'] = mac
        cfg['target_name'] = name
        cfg['auto_reconnect'] = True
        save_voice_config(cfg)
        ensure_voice_node_running()

        if ros_node and ros_node.voice_config_pub:
            msg = String()
            msg.data = json.dumps(cfg)
            ros_node.voice_config_pub.publish(msg)

        global _cached_bt_status, _last_bt_check_time
        _last_bt_check_time = time.time()
        _cached_bt_status = {
            'connected': success,
            'target_mac': mac,
            'target_name': name,
            'auto_reconnect': True
        }
        if ros_node and hasattr(ros_node, 'voice_status') and isinstance(ros_node.voice_status, dict):
            ros_node.voice_status['connected'] = success
            ros_node.voice_status['auto_reconnect'] = True

        return jsonify({'success': success, 'mac': mac, 'name': name, 'output': output})
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/bluetooth/disconnect', methods=['POST'])
def api_bluetooth_disconnect():
    """Putus koneksi perangkat Bluetooth aktif secara tuntas (PulseAudio + BlueZ + Watchdog)."""
    data = request.json or {}
    cfg = load_voice_config()
    mac = data.get('mac', '').strip() or cfg.get('target_mac', '')
    env = get_pulse_env()
    logs = []

    # 1. Matikan audio card profile di PulseAudio agar A2DP stream segera dilepas
    if mac:
        clean_mac = mac.replace(':', '_')
        try:
            res_pa = subprocess.run(['pactl', 'set-card-profile', f'bluez_card.{clean_mac}', 'off'],
                                    env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=2)
            if res_pa.stdout:
                logs.append(res_pa.stdout.strip())
        except Exception:
            pass

    # 2. Putus koneksi radio Bluetooth via bluetoothctl
    try:
        if mac:
            res_bt = subprocess.run(['bluetoothctl', 'disconnect', mac],
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=4)
            if res_bt.stdout:
                logs.append(res_bt.stdout.strip())
        # Global disconnect sebagai safety
        subprocess.run(['bluetoothctl', 'disconnect'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
    except Exception as e:
        logs.append(str(e))

    # 3. KUNCI UTAMA: Nonaktifkan auto_reconnect agar BluetoothWatchdog tidak langsung menyambung ulang!
    cfg['auto_reconnect'] = False
    save_voice_config(cfg)

    # 4. Beritahukan ROS 2 node voice agar watchdog realtime mematikan auto_reconnect
    if ros_node and ros_node.voice_config_pub:
        try:
            msg = String()
            msg.data = json.dumps(cfg)
            ros_node.voice_config_pub.publish(msg)
        except Exception:
            pass

    # 5. Reset cache status seketika agar UI dashboard langsung menampilkan status TERPUTUS
    global _cached_bt_status, _last_bt_check_time
    _last_bt_check_time = time.time()
    _cached_bt_status = {
        'connected': False,
        'target_mac': mac,
        'target_name': cfg.get('target_name', 'Bluetooth Speaker'),
        'auto_reconnect': False
    }
    if ros_node and hasattr(ros_node, 'voice_status') and isinstance(ros_node.voice_status, dict):
        ros_node.voice_status['connected'] = False
        ros_node.voice_status['auto_reconnect'] = False

    return jsonify({
        'success': True,
        'mac': mac,
        'connected': False,
        'auto_reconnect': False,
        'log': " ".join(logs)
    })


@app.route('/api/voice/config', methods=['GET', 'POST'])
def api_voice_config():
    """Ambil atau perbarui setting konfigurasi suara robot."""
    if request.method == 'GET':
        return jsonify({'success': True, 'config': load_voice_config()})

    data = request.json or {}
    cfg = load_voice_config()
    cfg.update(data)
    save_voice_config(cfg)

    if ros_node and ros_node.voice_config_pub:
        msg = String()
        msg.data = json.dumps(cfg)
        ros_node.voice_config_pub.publish(msg)

    return jsonify({'success': True, 'config': cfg})


@app.route('/api/voice/test', methods=['POST'])
def api_voice_test():
    """Keluarkan uji suara pada speaker robot via ROS 2 atau background worker (tanpa dobel suara)."""
    data = request.json or {}
    mode = data.get('mode', 'play')
    text = data.get('text', 'arrival')

    # Cek apakah node background (test_robot_voice.py --node) sedang aktif
    node_active = False
    try:
        chk = subprocess.run(['pgrep', '-f', 'test_robot_voice.py.*--node'],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        if chk.stdout.strip():
            node_active = True
    except Exception:
        pass

    # JIKA node aktif, kirim HANYA via topik ROS 2 agar tidak terjadi pemutaran ganda
    if node_active and ros_node:
        msg = String()
        msg.data = text
        if mode == 'say':
            ros_node.voice_say_pub.publish(msg)
        else:
            ros_node.voice_play_pub.publish(msg)
    else:
        # Jika node belum aktif, putar via background worker dan jalankan node
        play_voice_in_background(mode, text)
        ensure_voice_node_running()

    return jsonify({'success': True, 'mode': mode, 'text': text})


# =====================================================================
# GEMINI AI & VOICE COMMAND INTEGRATION
# =====================================================================
def get_gemini_api_key():
    """Dapatkan API Key Gemini dari env, file .env, atau settings."""
    key = os.environ.get('GEMINI_API_KEY', '').strip()
    if key:
        return key
    
    load_env_file()
    key = os.environ.get('GEMINI_API_KEY', '').strip()
    if key:
        return key

    return waypoints_config.get('settings', {}).get('gemini_api_key', '').strip()


def save_gemini_api_key(key):
    """Simpan API Key ke file .env lokal."""
    key = key.strip()
    ws_root = os.environ.get('AMR_WS', os.path.expanduser('~/Documents/amr_ws'))
    env_paths = [
        os.path.join(PKG_PATH, 'config', '.env'),
        os.path.join(ws_root, 'src', 'amr_dashboard', 'config', '.env'),
        os.path.join(ws_root, '.env'),
    ]
    for env_path in env_paths:
        try:
            os.makedirs(os.path.dirname(env_path), exist_ok=True)
            with open(env_path, 'w') as f:
                f.write(f'GEMINI_API_KEY="{key}"\n')
            print(f'[CONFIG] Gemini API Key disimpan ke {env_path}')
        except Exception as e:
            print(f'[WARN] Gagal menyimpan API Key ke {env_path}: {e}')
    os.environ['GEMINI_API_KEY'] = key


def call_gemini_api(user_text, system_instruction, api_key):
    """Panggil Gemini Flash API via HTTP POST (urllib) dengan fallback model cepat."""
    models = ["gemini-3.5-flash-lite", "gemini-3.5-flash", "gemini-3.8-flash"]
    last_err = None

    for model in models:
        try:
            url = f"https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent?key={api_key}"
            payload = {
                "contents": [{"role": "user", "parts": [{"text": user_text}]}],
                "systemInstruction": {"parts": [{"text": system_instruction}]},
                "generationConfig": {
                    "temperature": 0.2,
                    "responseMimeType": "application/json"
                }
            }
            data = json.dumps(payload).encode('utf-8')
            req = urllib.request.Request(
                url,
                data=data,
                headers={
                    'Content-Type': 'application/json',
                    'User-Agent': 'AMR-Delivery-Bot/1.0'
                }
            )
            with urllib.request.urlopen(req, timeout=8) as resp:
                res_data = json.loads(resp.read().decode('utf-8'))
                candidates = res_data.get('candidates', [])
                if candidates and 'content' in candidates[0]:
                    parts = candidates[0]['content'].get('parts', [])
                    for part in reversed(parts):
                        if 'text' in part and not part.get('thought'):
                            raw_text = part['text'].strip()
                            if raw_text.startswith('```json'):
                                raw_text = raw_text[7:]
                            if raw_text.startswith('```'):
                                raw_text = raw_text[3:]
                            if raw_text.endswith('```'):
                                raw_text = raw_text[:-3]
                            return json.loads(raw_text.strip())
        except Exception as e:
            print(f'[GEMINI WARN] Model {model} gagal: {e}')
            last_err = e
            continue
    raise last_err or ValueError("Gagal menghubungi model Gemini")


def find_point_by_name(name, points, point_type=None):
    """Cari titik di list waypoints secara fleksibel (exact atau substring)."""
    if not name:
        return None
    name_clean = name.strip().lower()
    for p in points:
        if p.get('name', '').strip().lower() == name_clean:
            return p
    for p in points:
        p_name = p.get('name', '').strip().lower()
        if name_clean in p_name or p_name in name_clean:
            return p
    if point_type:
        for p in points:
            if p.get('type') == point_type:
                return p
    return None


@app.route('/api/gemini/status')
def api_gemini_status():
    """Cek status konfigurasi Gemini API Key."""
    key = get_gemini_api_key()
    configured = bool(key)
    masked = ''
    if configured:
        masked = key[:6] + '...' + key[-4:] if len(key) > 10 else '******'
    return jsonify({'configured': configured, 'masked_key': masked})


@app.route('/api/gemini/save_key', methods=['POST'])
def api_gemini_save_key():
    """Simpan API Key ke .env lokal."""
    data = request.get_json() or {}
    key = data.get('api_key', '').strip()
    if not key:
        return jsonify({'success': False, 'error': 'API Key kosong'}), 400
    save_gemini_api_key(key)
    return jsonify({'success': True, 'message': 'API Key berhasil disimpan di konfigurasi lokal!'})


@app.route('/api/gemini/test', methods=['POST'])
def api_gemini_test():
    """Uji koneksi Gemini API."""
    data = request.get_json() or {}
    key = data.get('api_key', '').strip() or get_gemini_api_key()
    if not key:
        return jsonify({'success': False, 'error': 'API Key belum diisi'}), 400
    try:
        res = call_gemini_api(
            "Uji koneksi robot AMR.",
            "Jawab dalam JSON: {\"status\": \"ok\", \"reply\": \"Koneksi Gemini AI Berhasil! AMR siap menerima perintah suara.\"}",
            key
        )
        return jsonify({'success': True, 'message': res.get('reply', 'Koneksi Gemini AI Berhasil!')})
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/voice_command', methods=['POST'])
def api_voice_command():
    """Memproses perintah suara operator menggunakan Gemini AI."""
    data = request.get_json() or {}
    text = data.get('text', '').strip()
    if not text:
        return jsonify({'success': False, 'error': 'Teks perintah kosong'}), 400

    print(f'[VOICE] Menerima voice command: "{text}"')
    text_lower = text.lower()

    # Rule-based offline fast path untuk perintah stop / darurat
    if any(k in text_lower for k in ['stop', 'berhenti', 'batal', 'emergency']):
        if ros_node:
            ros_node.send_control('cancel')
        return jsonify({
            'success': True,
            'action': 'cancel',
            'spoken_response': 'Misi dibatalkan dan robot segera dihentikan.',
            'text': text
        })

    # Rule-based offline fast path untuk matikan jetson / power off
    if any(k in text_lower for k in ['matikan robot', 'matikan jetson', 'power off', 'shutdown', 'shut down']):
        ok, msg = execute_system_power('poweroff')
        if not ok:
            return jsonify({'success': False, 'action': 'poweroff', 'error': msg, 'spoken_response': msg, 'text': text})
        return jsonify({
            'success': True,
            'action': 'poweroff',
            'spoken_response': 'Mematikan sistem Jetson Nano. Sampai jumpa.',
            'text': text
        })

    if any(k in text_lower for k in ['reboot robot', 'reboot jetson', 'restart robot', 'restart jetson', 'mulai ulang robot', 'mulai ulang jetson']):
        ok, msg = execute_system_power('reboot')
        if not ok:
            return jsonify({'success': False, 'action': 'reboot', 'error': msg, 'spoken_response': msg, 'text': text})
        return jsonify({
            'success': True,
            'action': 'reboot',
            'spoken_response': 'Memulai ulang sistem Jetson Nano.',
            'text': text
        })

    # Cek API Key
    api_key = get_gemini_api_key()
    if not api_key:
        msg = 'API Key Gemini belum dikonfigurasi. Silakan masukkan API Key di menu Setting.'
        return jsonify({
            'success': False,
            'error': msg,
            'spoken_response': msg,
            'text': text
        }), 400

    points = waypoints_config.get('predefined_points', [])
    home = waypoints_config.get('home_position', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})

    points_desc = "\n".join([
        f"- {p.get('name')} (tipe: {p.get('type')}, x={p.get('x')}, y={p.get('y')})"
        for p in points
    ])
    if not points_desc:
        points_desc = "(Belum ada titik tersimpan di peta)"

    system_instruction = f"""
Kamu adalah asisten AI pengendali Autonomous Mobile Robot (AMR) Delivery.
Tugasmu adalah menganalisis ucapan perintah operator manusia dan mengubahnya menjadi keputusan tindakan robot.

DAFTAR TITIK LOKASI DI PETA:
{points_desc}
Titik Home/Docking: (x={home.get('x')}, y={home.get('y')})

FORMAT OUTPUT WAJIB BERUPA JSON VALID dengan struktur:
{{
  "action": "delivery" | "return_home" | "cancel" | "status" | "chat",
  "pickup": "<nama titik pickup persis dari daftar, atau null>",
  "delivery": "<nama titik delivery persis dari daftar, atau null>",
  "spoken_response": "<kalimat balasan singkat, ramah, dan jelas dalam Bahasa Indonesia untuk diucapkan robot>"
}}

PANDUAN:
1. Jika operator meminta mengambil barang, mengantar barang, atau mengantar ke lokasi tertentu:
   - action: "delivery"
   - Pilih nama titik pickup dan delivery yang paling sesuai dari daftar lokasi.
   - Jika titik pickup tidak disebutkan jelas, gunakan titik pickup pertama yang tersedia.
   - Contoh spoken_response: "Baik, saya segera mengambil barang di [pickup] dan mengantarkannya ke [delivery]."
2. Jika operator meminta robot pulang, kembali ke home, atau docking:
   - action: "return_home"
   - spoken_response: "Baik, saya segera kembali ke titik awal."
3. Jika operator meminta robot berhenti / batalkan:
   - action: "cancel"
   - spoken_response: "Perintah diterima, pergerakan dihentikan."
4. Jika operator menanyakan posisi, kondisi, atau sedang apa:
   - action: "status"
   - spoken_response: "Saat ini saya standby siap menerima tugas."
5. Jika sapaan atau percakapan umum:
   - action: "chat"
   - spoken_response: respon ramah dan tawarkan bantuan pengantaran barang.
"""

    try:
        decision = call_gemini_api(text, system_instruction, api_key)
        action = decision.get('action', 'chat')
        spoken_response = decision.get('spoken_response', 'Perintah diterima.')

        execution_info = {}

        if action in ['delivery', 'pick_and_deliver', 'pickup', 'deliver'] or 'deliver' in action or 'pick' in action:
            pickup_name = decision.get('pickup')
            delivery_name = decision.get('delivery')

            pickup_pt = find_point_by_name(pickup_name, points, 'pickup')
            delivery_pt = find_point_by_name(delivery_name, points, 'delivery')

            if not pickup_pt:
                pickup_pt = next((p for p in points if p.get('type') == 'pickup'), None)
            if not delivery_pt:
                delivery_pt = next((p for p in points if p.get('type') == 'delivery'), None)

            # Jika operator hanya menyebutkan titik tujuan tanpa pickup (Pengiriman Langsung / Direct Dispatch)
            if delivery_pt and not pickup_name and ros_node:
                task = {
                    'type': 'direct',
                    'delivery': {
                        'name': delivery_pt.get('name'),
                        'x': float(delivery_pt.get('x', 0)),
                        'y': float(delivery_pt.get('y', 0)),
                        'yaw': float(delivery_pt.get('yaw', 0.0))
                    }
                }
                ros_node.send_delivery_tasks([task])
                execution_info = {'task': task, 'executed': True}
            elif pickup_pt and delivery_pt and ros_node:
                task = {
                    'type': 'standard',
                    'pickup': {
                        'name': pickup_pt.get('name'),
                        'x': float(pickup_pt.get('x', 0)),
                        'y': float(pickup_pt.get('y', 0)),
                        'yaw': float(pickup_pt.get('yaw', 0.0))
                    },
                    'delivery': {
                        'name': delivery_pt.get('name'),
                        'x': float(delivery_pt.get('x', 0)),
                        'y': float(delivery_pt.get('y', 0)),
                        'yaw': float(delivery_pt.get('yaw', 0.0))
                    }
                }
                ros_node.send_delivery_tasks([task])
                execution_info = {'task': task, 'executed': True}
            else:
                if not points:
                    spoken_response = "Maaf, belum ada titik lokasi yang tersimpan di peta. Silakan tambahkan titik di menu Setting."
                else:
                    spoken_response = "Maaf, saya tidak dapat menemukan lokasi yang dimaksud di dalam daftar titik peta."

        elif action == 'return_home':
            if ros_node:
                ros_node.send_control('cancel')
            execution_info = {'action': 'return_home', 'executed': True}

        elif action == 'cancel':
            if ros_node:
                ros_node.send_control('cancel')
            execution_info = {'action': 'cancel', 'executed': True}

        elif action == 'status':
            if ros_node:
                with ros_node.lock:
                    st = ros_node.delivery_status.get('current_phase', 'idle')
                    pose = ros_node.robot_pose
                    spoken_response = f"Status robot saat ini {st}, berada di koordinat x {pose.get('x', 0):.1f} dan y {pose.get('y', 0):.1f}."

        return jsonify({
            'success': True,
            'decision': decision,
            'execution': execution_info,
            'spoken_response': spoken_response,
            'text': text
        })

    except Exception as e:
        print(f'[ERROR] voice_command error: {e}')
        return jsonify({
            'success': False,
            'error': str(e),
            'spoken_response': 'Maaf, terjadi gangguan saat memproses perintah ke AI Gemini.',
            'text': text
        }), 500


_placeholder_jpeg_cache = None

def get_placeholder_frame():
    """Hasilkan gambar placeholder jika belum ada frame dari kamera ROS2."""
    global _placeholder_jpeg_cache
    if _placeholder_jpeg_cache is not None:
        return _placeholder_jpeg_cache
    
    if HAS_CAMERA:
        img = np.zeros((360, 640, 3), dtype=np.uint8)
        img[:] = (25, 20, 15)  # Dark navy background
        cv2.putText(img, "KAMERA AMR - STANDBY", (140, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 255), 2)
        cv2.putText(img, "Menunggu signal /camera/image_raw...", (140, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1)
        _, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        _placeholder_jpeg_cache = jpeg.tobytes()
        return _placeholder_jpeg_cache
    return b''


@app.route('/api/camera/status')
def api_camera_status():
    """Status real-time proses Camera Publisher."""
    return jsonify({
        'active': is_camera_active(),
        'ready': is_camera_ready()
    })


@app.route('/api/camera/start', methods=['POST'])
def api_camera_start():
    """Jalankan camera_publisher.py di background."""
    global CAMERA_PROC
    if is_camera_active():
        return jsonify({
            'success': True,
            'active': True,
            'ready': is_camera_ready(),
            'message': 'Kamera sudah aktif!'
        })

    setup_parts = get_ros_launch_prefix()
    ws_roots = get_workspace_roots()

    cam_script = None
    for wr in ws_roots:
        cand = os.path.join(wr, 'src', 'amr_simulation', 'scripts', 'camera_publisher.py')
        if os.path.exists(cand):
            cam_script = cand
            break

    if cam_script:
        setup_parts.append(f'exec python3 "{cam_script}"')
    else:
        setup_parts.append('exec ros2 run amr_simulation camera_publisher.py')

    full_cmd = ' && '.join(setup_parts)

    try:
        with CAMERA_LOCK:
            CAMERA_PROC = subprocess.Popen(
                ['/bin/bash', '-c', full_cmd],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid
            )
        time.sleep(0.5)
        return jsonify({
            'success': True,
            'active': True,
            'ready': is_camera_ready(),
            'message': 'Kamera USB berhasil dinyalakan! Menyiapkan stream video...'
        })
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/camera/stop', methods=['POST'])
def api_camera_stop():
    """Hentikan proses camera_publisher."""
    stop_camera_process()
    return jsonify({
        'success': True,
        'active': False,
        'message': 'Kamera USB berhasil dimatikan.'
    })


@app.route('/api/human/status')
def api_human_status():
    """Status proses Human Awareness AI node."""
    info = None
    if ros_node is not None:
        with ros_node.lock:
            info = ros_node.human_info
    return jsonify({
        'active': is_human_node_active(),
        'ready': is_human_node_ready(),
        'info': info
    })


@app.route('/api/human/start', methods=['POST'])
def api_human_start():
    """Jalankan human_awareness_node.py di background (mandiri tanpa navigasi)."""
    global HUMAN_NODE_PROC
    if is_human_node_active():
        return jsonify({
            'success': True,
            'active': True,
            'ready': is_human_node_ready(),
            'message': 'Human Awareness AI sudah aktif!'
        })

    # Pastikan kamera USB aktif terlebih dahulu agar node menerima frame
    if not is_camera_active():
        api_camera_start()
        time.sleep(1.0)

    setup_parts = get_ros_launch_prefix()
    ws_roots = get_workspace_roots()

    human_script = None
    for wr in ws_roots:
        cand = os.path.join(wr, 'src', 'amr_simulation', 'scripts', 'human_awareness_node.py')
        if os.path.exists(cand):
            human_script = cand
            break

    cmd_args = '--source ros --image-topic /camera/image_raw/compressed --no-display'
    if human_script:
        setup_parts.append(f'exec python3 "{human_script}" {cmd_args}')
    else:
        setup_parts.append(f'exec ros2 run amr_simulation human_awareness_node.py {cmd_args}')

    full_cmd = ' && '.join(setup_parts)

    try:
        with HUMAN_NODE_LOCK:
            HUMAN_NODE_PROC = subprocess.Popen(
                ['/bin/bash', '-c', full_cmd],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid
            )
        time.sleep(0.8)
        return jsonify({
            'success': True,
            'active': True,
            'ready': is_human_node_ready(),
            'message': 'Human Awareness AI (YOLO) dijalankan! Menunggu model memuat ke GPU Jetson...'
        })
    except Exception as e:
        return jsonify({'success': False, 'error': str(e)}), 500


@app.route('/api/human/stop', methods=['POST'])
def api_human_stop():
    """Hentikan proses human_awareness_node."""
    stop_human_node_process()
    return jsonify({
        'success': True,
        'active': False,
        'message': 'Human Awareness AI berhasil dihentikan.'
    })


@app.route('/api/camera/stream')
def api_camera_stream():
    """MJPEG stream dari kamera AMR (dioptimalkan untuk latency ultra-rendah dan anti-lag)."""
    if not HAS_CAMERA or ros_node is None:
        return jsonify({'error': 'Kamera tidak tersedia'}), 503
    
    def generate():
        last_sent = None
        while True:
            with ros_node.lock:
                frame = ros_node.latest_frame
            if frame:
                if frame != last_sent:
                    last_sent = frame
                    yield (b'--frame\r\n'
                           b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
            else:
                placeholder = get_placeholder_frame()
                if placeholder != last_sent:
                    last_sent = placeholder
                    yield (b'--frame\r\n'
                           b'Content-Type: image/jpeg\r\n\r\n' + placeholder + b'\r\n')
            # 0.05 detik = ~20 FPS. Sangat mulus di mata, hemat CPU Jetson, dan tidak menumpuk antrian Wi-Fi
            time.sleep(0.05)
    
    return Response(generate(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/api/camera/snapshot')
def api_camera_snapshot():
    """Single snapshot dari kamera."""
    if not HAS_CAMERA or ros_node is None:
        return jsonify({'error': 'Kamera tidak tersedia'}), 503
    
    with ros_node.lock:
        frame = ros_node.latest_frame
    
    if frame:
        return Response(frame, mimetype='image/jpeg')
    return Response(get_placeholder_frame(), mimetype='image/jpeg')


# =====================================================================
# SYSTEM POWER MANAGEMENT (JETSON NANO / AMR HARDWARE)
# =====================================================================
def get_system_uptime_seconds():
    """Membaca uptime sistem dari /proc/uptime."""
    try:
        with open('/proc/uptime', 'r') as f:
            return float(f.readline().split()[0])
    except Exception:
        return 0.0


def get_system_cpu_temp():
    """Membaca suhu CPU / SOC (Celsius) dari thermal zones."""
    try:
        for z in ('thermal_zone0', 'thermal_zone1', 'thermal_zone2'):
            p = f'/sys/devices/virtual/thermal/{z}/temp'
            if os.path.exists(p):
                with open(p, 'r') as f:
                    val = float(f.read().strip())
                    if val > 1000:
                        val /= 1000.0
                    return round(val, 1)
    except Exception:
        pass
    return None


def get_power_setup_command():
    """Perintah sekali jalan di terminal Jetson untuk mengaktifkan sudo poweroff/reboot tanpa password."""
    try:
        user = pwd.getpwuid(os.getuid()).pw_name
    except Exception:
        user = os.environ.get('USER', 'jetson')
    return (
        f"echo '{user} ALL=(root) NOPASSWD: /sbin/poweroff, /sbin/reboot, /sbin/shutdown, "
        f"/usr/sbin/poweroff, /usr/sbin/reboot, /usr/sbin/shutdown, /bin/systemctl, /usr/bin/systemctl' "
        f"| sudo tee /etc/sudoers.d/amr-power && sudo chmod 0440 /etc/sudoers.d/amr-power"
    )


def check_system_power_permission(action='poweroff'):
    """
    Memeriksa apakah proses dashboard memiliki izin mematikan/reboot OS tanpa prompt password.
    Mengembalikan (boleh: bool, metode: str).
    """
    if os.geteuid() == 0:
        return True, 'root'

    target_bins = (
        ['/sbin/poweroff', '/usr/sbin/poweroff', '/sbin/shutdown', '/usr/sbin/shutdown', '/bin/systemctl', '/usr/bin/systemctl']
        if action == 'poweroff'
        else ['/sbin/reboot', '/usr/sbin/reboot', '/sbin/shutdown', '/usr/sbin/shutdown', '/bin/systemctl', '/usr/bin/systemctl']
    )

    sudo_bin = shutil.which('sudo')
    if sudo_bin:
        for b in target_bins:
            if not os.path.exists(b):
                continue
            try:
                res = subprocess.run([sudo_bin, '-n', '-l', b], capture_output=True, text=True, timeout=1.5)
                if res.returncode == 0:
                    return True, f'sudo:{b}'
            except Exception:
                pass

    pkcheck_bin = shutil.which('pkcheck')
    if pkcheck_bin:
        polkit_action = 'org.freedesktop.login1.power-off' if action == 'poweroff' else 'org.freedesktop.login1.reboot'
        try:
            res = subprocess.run(
                [pkcheck_bin, '--action-id', polkit_action, '--process', str(os.getpid())],
                capture_output=True, text=True, timeout=1.5
            )
            if res.returncode == 0:
                return True, 'polkit'
        except Exception:
            pass

    return False, 'missing_permission'


def execute_system_power(action='poweroff'):
    """
    Eksekusi shutdown atau reboot pada sistem Linux (Jetson Nano / Host PC).
    Aksi valid: 'poweroff' atau 'reboot'.
    """
    if action not in ('poweroff', 'reboot'):
        return False, f"Aksi '{action}' tidak valid. Harus 'poweroff' atau 'reboot'."

    has_perm, method = check_system_power_permission(action)
    if not has_perm:
        return (
            False,
            f"Jetson menolak perintah {action} tanpa password (sudoers NOPASSWD / Polkit belum aktif). "
            f"Jalankan perintah setup satu kali di terminal Jetson."
        )

    global ros_node
    # 1. Safety stop robot: kirim kecepatan 0 beberapa kali
    if ros_node is not None:
        try:
            stop_msg = Twist()
            for _ in range(3):
                ros_node.cmd_vel_pub.publish(stop_msg)
                time.sleep(0.04)
            if hasattr(ros_node, 'cancel_navigation'):
                ros_node.cancel_navigation()
        except Exception as e:
            print(f"[SYSTEM-POWER] Error stopping robot: {e}")

    # 2. Mainkan notifikasi audio bila speaker aktif
    try:
        if ros_node and hasattr(ros_node, 'voice_say_pub'):
            txt = 'Mematikan sistem Jetson Nano. Sampai jumpa.' if action == 'poweroff' else 'Memulai ulang sistem Jetson Nano.'
            ros_node.voice_say_pub.publish(String(data=txt))
    except Exception:
        pass

    # 3. Eksekusi perintah power di thread terpisah dengan jeda 1.2 detik
    # agar HTTP response sempat kembali 200 OK ke antarmuka web browser
    def _power_worker():
        time.sleep(1.2)
        print(f"[SYSTEM-POWER] Memulai proses {action} sistem (metode terdeteksi: {method})...", flush=True)

        # Hentikan node ROS & hardware dengan rapi sebelum OS halt
        for stop_fn in (stop_navigation_process, stop_slam_process, stop_arduino_process, stop_camera_process, stop_human_node_process):
            try:
                stop_fn()
            except Exception:
                pass

        if action == 'poweroff':
            raw_cmds = [
                ['sudo', '-n', '/sbin/poweroff'],
                ['sudo', '-n', '/usr/sbin/poweroff'],
                ['sudo', '-n', '/sbin/shutdown', '-h', 'now'],
                ['sudo', '-n', '/usr/sbin/shutdown', '-h', 'now'],
                ['sudo', '-n', '/bin/systemctl', 'poweroff', '-i'],
                ['sudo', '-n', '/usr/bin/systemctl', 'poweroff', '-i'],
                ['systemctl', 'poweroff'],
                ['systemctl', 'poweroff', '-i'],
                ['dbus-send', '--system', '--print-reply', '--dest=org.freedesktop.login1',
                 '/org/freedesktop/login1', 'org.freedesktop.login1.Manager.PowerOff', 'boolean:true'],
                ['/sbin/poweroff'],
            ]
        else:
            raw_cmds = [
                ['sudo', '-n', '/sbin/reboot'],
                ['sudo', '-n', '/usr/sbin/reboot'],
                ['sudo', '-n', '/sbin/shutdown', '-r', 'now'],
                ['sudo', '-n', '/usr/sbin/shutdown', '-r', 'now'],
                ['sudo', '-n', '/bin/systemctl', 'reboot', '-i'],
                ['sudo', '-n', '/usr/bin/systemctl', 'reboot', '-i'],
                ['systemctl', 'reboot'],
                ['systemctl', 'reboot', '-i'],
                ['dbus-send', '--system', '--print-reply', '--dest=org.freedesktop.login1',
                 '/org/freedesktop/login1', 'org.freedesktop.login1.Manager.Reboot', 'boolean:true'],
                ['/sbin/reboot'],
            ]

        for cmd in raw_cmds:
            exe = cmd[2] if cmd[0] == 'sudo' else cmd[0]
            if exe.startswith('/') and not os.path.exists(exe):
                continue
            if not exe.startswith('/') and not shutil.which(exe):
                continue
            try:
                print(f"[SYSTEM-POWER] Menjalankan: {' '.join(cmd)}", flush=True)
                res = subprocess.run(cmd, capture_output=True, text=True, timeout=8)
                if res.returncode == 0:
                    print(f"[SYSTEM-POWER] Berhasil dieksekusi via {' '.join(cmd)}", flush=True)
                    return
                else:
                    print(f"[SYSTEM-POWER] Gagal ({res.returncode}): {res.stderr.strip()}", flush=True)
            except Exception as ex:
                print(f"[SYSTEM-POWER] Exception saat menjalankan {' '.join(cmd)}: {ex}", flush=True)

    t = threading.Thread(target=_power_worker, daemon=True)
    t.start()
    return True, f"Perintah {action} berhasil dijadwalkan ({method})."


@app.route('/api/system/status')
def api_system_status():
    """Mengembalikan metrik sistem: uptime, suhu CPU, dan ketersediaan kontrol daya."""
    uptime_sec = get_system_uptime_seconds()
    hours = int(uptime_sec // 3600)
    minutes = int((uptime_sec % 3600) // 60)
    uptime_str = f"{hours}j {minutes}m" if hours > 0 else f"{minutes} menit"
    can_poweroff, power_method = check_system_power_permission('poweroff')

    return jsonify({
        'uptime_seconds': uptime_sec,
        'uptime_text': uptime_str,
        'cpu_temp': get_system_cpu_temp(),
        'can_poweroff': can_poweroff,
        'power_method': power_method,
        'power_setup_cmd': None if can_poweroff else get_power_setup_command(),
        'timestamp': time.time()
    })


@app.route('/api/system/power', methods=['POST'])
def api_system_power():
    """Endpoint kendali daya sistem Jetson Nano."""
    data = request.get_json(silent=True) or {}
    action = data.get('action', 'poweroff').strip().lower()
    ok, msg = execute_system_power(action)
    if ok:
        return jsonify({'success': True, 'action': action, 'message': msg})
    return jsonify({
        'success': False,
        'action': action,
        'error': msg,
        'setup_cmd': get_power_setup_command()
    }), 403


@app.route('/api/system/poweroff', methods=['POST'])
def api_system_poweroff():
    """Alias cepat untuk mematikan Jetson Nano."""
    ok, msg = execute_system_power('poweroff')
    if ok:
        return jsonify({'success': True, 'action': 'poweroff', 'message': msg})
    return jsonify({
        'success': False,
        'action': 'poweroff',
        'error': msg,
        'setup_cmd': get_power_setup_command()
    }), 403


@app.route('/api/system/reboot', methods=['POST'])
def api_system_reboot():
    """Alias cepat untuk me-reboot Jetson Nano."""
    ok, msg = execute_system_power('reboot')
    if ok:
        return jsonify({'success': True, 'action': 'reboot', 'message': msg})
    return jsonify({
        'success': False,
        'action': 'reboot',
        'error': msg,
        'setup_cmd': get_power_setup_command()
    }), 403


# =====================================================================
# MAIN — Jalankan Flask + ROS2
# =====================================================================
def main(args=None):
    global ros_node, DASHBOARD_START_TIME
    DASHBOARD_START_TIME = time.time()
    
    print('='*60)
    print('  AMR DELIVERY DASHBOARD SERVER')
    print('  Memulai Flask + ROS2...')
    if 'ROS_DOMAIN_ID' not in os.environ:
        os.environ['ROS_DOMAIN_ID'] = '0'
    if 'ROS_LOCALHOST_ONLY' not in os.environ:
        os.environ['ROS_LOCALHOST_ONLY'] = '0'
    print(f'  [ROS ENV] Domain: {os.environ.get("ROS_DOMAIN_ID")} | Localhost: {os.environ.get("ROS_LOCALHOST_ONLY")}')
    print('='*60)
    
    # Inisialisasi ROS2
    rclpy.init(args=args)
    ros_node = DashboardNode()

    # Inisialisasi config & database
    load_waypoints_config()
    init_database()
    
    # Spin ROS2 di thread terpisah
    def ros_spin():
        try:
            rclpy.spin(ros_node)
        except Exception:
            pass
    
    ros_thread = threading.Thread(target=ros_spin, daemon=True)
    ros_thread.start()
    ensure_voice_node_running()
    
    print(f'\n[SERVER] Templates: {TEMPLATE_DIR}')
    print(f'[SERVER] Static: {STATIC_DIR}')
    print(f'[SERVER] Database: {DB_PATH}')
    print(f'[SERVER] Kamera: {"AKTIF" if HAS_CAMERA else "NONAKTIF"}')
    print(f'\n{"="*60}')
    print(f'  Dashboard siap di: http://0.0.0.0:5000')
    print(f'  Buka dari HP: http://<IP_JETSON>:5000')
    print(f'{"="*60}\n')
    
    try:
        # Jalankan Flask (host 0.0.0.0 agar bisa diakses dari HP)
        app.run(host='0.0.0.0', port=5000, debug=False, threaded=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop_waypoint_manager_process()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()