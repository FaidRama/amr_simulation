#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
=============================================================================
TOOL EVALUASI & LOGGER NAVIGASI SKRIPSI AMR-01 (VERSI REVISI PASCASIDANG v3)
Fungsi:
  1. Merekam telemetri navigasi real-time (50 Hz via /odom):
       - /odom (posisi, yaw, kecepatan aktual terfilter spike encoder)
       - /amcl_pose (posisi & yaw dalam frame 'map' untuk Path Deviation akurat)
       - /cmd_vel (perintah mentah DWB, ~8 Hz) & /cmd_vel_safe (perintah aman adaptif, ~20 Hz)
       - /human_state (NORMAL / REDUCED_SPEED / SAFE_STOP)
       - /human_nav_mode (NORMAL / REDUCED_SPEED / WAIT_HUMAN / BYPASS_HUMAN)
       - /human_info (JSON YOLO: confidence, infer_ms, fps, distance_m, persons, activity)
       - /scan_filtered (/scan fallback aman) untuk Minimum Clearance
       - /plan (global path A* dalam frame 'map', multi-leg aware untuk rute PP)
  2. Merekam stabilitas siklus 3 lapisan kontrol sesuai Subbab 3.5.2:
       - Odometri (/odom, target 50 Hz / 20 ms)
       - DWB Local Controller (/cmd_vel, target 8 Hz / 125 ms)
       - Adaptive Velocity Constraint (/cmd_vel_safe, target 20 Hz / 50 ms)
  3. Merekam beban komputasi Jetson (CPU % & RAM %) tiap 1,0 detik (ultra-ringan
     via /proc/stat & /proc/meminfo — tanpa perlu instal library tambahan).
  4. Merekam metadata waktu pengujian nyata (WIB), sesi (--waktu pagi/siang/malam),
     dan intensitas cahaya (--lux) beserta metrik deteksi kamera untuk analisis
     variasi pencahayaan pada mode Adaptif.
  5. Otomatis menghasilkan:
       - File CSV rekaman lengkap per-timestamp + ringkasan header 7 metrik & per-state FSM
       - File PNG Grafik 3-Subplot (Profil Kecepatan FSM, Clearance, Trajektori 2D)
=============================================================================
"""

import os
import sys
import json
import time
import math
import argparse
from datetime import datetime

import numpy as np
import matplotlib
matplotlib.use('Agg')  # Headless render (aman dijalankan via SSH / Jetson)
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def quaternion_to_yaw(qx, qy, qz, qw):
    """Konversi quaternion ke sudut yaw orientasi robot (radian)."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    """Normalisasi sudut ke rentang [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def polyline_length(pts):
    """Hitung panjang total jalur 2D [(x, y), ...] dalam meter."""
    if not pts or len(pts) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(pts)):
        total += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
    return total


class LightweightSystemMonitor:
    """Monitor CPU (%) dan RAM (%) ultra-ringan di Linux Jetson via /proc tanpa dependensi eksternal."""

    def __init__(self):
        self._prev_idle = None
        self._prev_total = None
        self.cpu_pct = 0.0
        self.ram_pct = 0.0
        self._psutil = None
        try:
            import psutil  # opsional fallback jika tersedia
            self._psutil = psutil
            self._psutil.cpu_percent(interval=None)
        except Exception:
            self._psutil = None
        self.sample()

    def sample(self):
        # 1. CPU (%) via /proc/stat (Linux / Jetson)
        if os.path.exists('/proc/stat'):
            try:
                with open('/proc/stat', 'r') as f:
                    parts = f.readline().split()
                vals = [int(v) for v in parts[1:]]
                idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
                total = sum(vals)
                if self._prev_total is not None and total > self._prev_total:
                    dt_total = total - self._prev_total
                    dt_idle = idle - self._prev_idle
                    self.cpu_pct = max(0.0, min(100.0, 100.0 * (1.0 - float(dt_idle) / float(dt_total))))
                self._prev_idle = idle
                self._prev_total = total
            except Exception:
                pass
        elif self._psutil is not None:
            try:
                self.cpu_pct = float(self._psutil.cpu_percent(interval=None))
            except Exception:
                pass

        # 2. RAM (%) via /proc/meminfo (Linux / Jetson)
        if os.path.exists('/proc/meminfo'):
            try:
                mem_total = 0.0
                mem_avail = 0.0
                with open('/proc/meminfo', 'r') as f:
                    for line in f:
                        if line.startswith('MemTotal:'):
                            mem_total = float(line.split()[1])
                        elif line.startswith('MemAvailable:'):
                            mem_avail = float(line.split()[1])
                        if mem_total > 0 and mem_avail > 0:
                            break
                if mem_total > 0:
                    self.ram_pct = max(0.0, min(100.0, 100.0 * (1.0 - mem_avail / mem_total)))
            except Exception:
                pass
        elif self._psutil is not None:
            try:
                self.ram_pct = float(self._psutil.virtual_memory().percent)
            except Exception:
                pass

        return self.cpu_pct, self.ram_pct


def resolve_thesis_output_dir(subfolder):
    """Simpan hasil ke <workspace_root>/hasil_data_pengujian_skripsi/<subfolder>."""
    for base in (os.path.dirname(os.path.abspath(__file__)), os.getcwd()):
        cur = os.path.abspath(base)
        while True:
            if os.path.isdir(os.path.join(cur, '.git')) or (
                os.path.basename(cur) != 'src'
                and os.path.isdir(os.path.join(cur, 'src', 'amr_simulation'))
                and os.path.isdir(os.path.join(cur, 'src', 'amr_dashboard'))
            ):
                return os.path.join(cur, 'hasil_data_pengujian_skripsi', subfolder)
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    for ws in (os.path.expanduser('~/deliver_amr'), os.path.expanduser('~/Documents/amr_ws')):
        if os.path.isdir(ws):
            return os.path.join(ws, 'hasil_data_pengujian_skripsi', subfolder)
    return os.path.join(os.getcwd(), 'hasil_data_pengujian_skripsi', subfolder)


class EvaluasiNavigasiNode(Node):
    def __init__(self, mode, skenario, label, waktu='umum', lux=None, out_dir=None, robot_radius=0.29):
        super().__init__('evaluasi_navigasi_skripsi_node')

        self.mode = mode.upper()            # BASELINE atau ADAPTIF
        self.skenario = skenario            # statis / dinamis / manusia
        self.label = label
        self.waktu = waktu.lower()          # pagi / siang / sore / malam / umum
        self.lux = lux                      # float atau None
        self.out_dir = os.path.expanduser(out_dir) if out_dir else resolve_thesis_output_dir('pengujian_navigasi_fsm')
        os.makedirs(self.out_dir, exist_ok=True)

        self.robot_radius = float(robot_radius)  # Radius sasis robot (0.29-0.30 meter)

        # Monitor CPU & RAM ringan (1 Hz)
        self.sys_mon = LightweightSystemMonitor()
        self.latest_cpu_pct = 0.0
        self.latest_ram_pct = 0.0
        self.cpu_samples_1hz = []
        self.ram_samples_1hz = []

        # Buffer rekaman data (50 Hz mengikuti /odom)
        self.timestamps = []
        self.pos_x = []
        self.pos_y = []
        self.yaw = []
        self.amcl_x = []
        self.amcl_y = []
        self.amcl_yaw = []
        self.vel_linear = []
        self.vel_angular = []
        self.cmd_linear = []
        self.cmd_angular = []
        self.safe_linear = []
        self.safe_angular = []
        self.human_states = []
        self.human_nav_modes = []
        self.min_clearances = []
        self.cpu_series = []
        self.ram_series = []
        self.leg_indices = []

        # Buffer data persepsi kamera/YOLO (/human_info) untuk analisis variasi waktu pagi/siang/malam
        self.human_persons_series = []
        self.human_dist_series = []
        self.human_conf_series = []
        self.human_activity_series = []
        self.yolo_infer_ms_series = []
        self.yolo_fps_series = []

        # Buffer multi-leg Global Path A* (/plan) agar replanning 0.5 Hz tidak menimpa jalur awal
        # Setiap elemen: {'pts': [(x, y), ...], 'length': float, 'goal': (gx, gy)}
        self.leg_plans = []
        self.current_leg_idx = -1

        # Pelacakan siklus kontrol 3 lapisan (Metrik #5 Subbab 3.5.2)
        self._last_cmd_vel_wall = None
        self._last_cmd_safe_wall = None
        self.cmd_vel_dts = []     # Target DWB: ~125 ms (8 Hz)
        self.cmd_safe_dts = []    # Target Adaptive Velocity: ~50 ms (20 Hz)

        # State realtime
        self.current_human_state = "NORMAL"
        self.current_human_nav_mode = "NORMAL"
        self.current_cmd_v = 0.0
        self.current_cmd_w = 0.0
        self.current_safe_v = 0.0
        self.current_safe_w = 0.0
        self.last_valid_v_lin = 0.0
        self.last_valid_v_ang = 0.0
        self.encoder_spike_count = 0

        self.latest_amcl_x = float('nan')
        self.latest_amcl_y = float('nan')
        self.latest_amcl_yaw = float('nan')
        self.has_amcl = False

        self.latest_clearance = 5.0
        self.has_filtered_scan = False
        self.has_human_info = False
        self.last_human_info_wall = 0.0
        self.latest_human_persons = 0
        self.latest_human_dist = float('nan')
        self.latest_human_conf = float('nan')
        self.latest_human_activity = "NONE"
        self.latest_yolo_infer_ms = float('nan')
        self.latest_yolo_fps = float('nan')

        self.is_recording = False
        self.start_wall_time = None
        self.end_wall_time = None
        self.start_dt_str = None
        self.end_dt_str = None

        # QoS Profile:
        # Catatan DDS ROS 2 Foxy: subscriber RELIABLE + VOLATILE (reliable_qos) kompatibel dengan
        # publisher VOLATILE maupun TRANSIENT_LOCAL, sehingga /plan dan /amcl_pose pasti diterima.
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # Subscriptions
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.on_odom, reliable_qos)
        self.sub_amcl = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose, reliable_qos)
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, reliable_qos)
        self.sub_cmd_safe = self.create_subscription(Twist, '/cmd_vel_safe', self.on_cmd_vel_safe, reliable_qos)
        self.sub_human = self.create_subscription(String, '/human_state', self.on_human_state, reliable_qos)
        self.sub_human_mode = self.create_subscription(String, '/human_nav_mode', self.on_human_nav_mode, reliable_qos)
        self.sub_human_info = self.create_subscription(String, '/human_info', self.on_human_info, reliable_qos)
        self.sub_scan = self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, sensor_qos)
        self.sub_scan_raw = self.create_subscription(LaserScan, '/scan', self.on_scan_raw, sensor_qos)
        self.sub_plan = self.create_subscription(Path, '/plan', self.on_plan, reliable_qos)

        # Timer 1 Hz untuk sampling CPU & RAM (sangat ringan)
        self.timer_sys = self.create_timer(1.0, self.on_sys_timer)

        lux_info = f"{self.lux:.1f} lux" if self.lux is not None else "N/A"
        self.get_logger().info("============================================================")
        self.get_logger().info("📊 [LOGGER EVALUASI NAVIGASI SKRIPSI v3] AKTIF & STANDBY")
        self.get_logger().info(f"   Mode       : {self.mode}")
        self.get_logger().info(f"   Skenario   : {self.skenario}")
        self.get_logger().info(f"   Sesi Waktu : {self.waktu.upper()} | Cahaya: {lux_info}")
        self.get_logger().info(f"   Label      : {self.label}")
        self.get_logger().info("   Monitor    : /odom, /amcl_pose, /plan, /cmd_vel (8Hz), /cmd_vel_safe (20Hz)")
        self.get_logger().info("                /human_state, /human_nav_mode, /human_info (YOLO), CPU & RAM")
        self.get_logger().info(f"   Output     : {self.out_dir}")
        self.get_logger().info("============================================================")
        self.get_logger().info("⏳ Menunggu robot mulai bergerak (/odom atau /cmd_vel)...")

    def on_sys_timer(self):
        cpu, ram = self.sys_mon.sample()
        self.latest_cpu_pct = cpu
        self.latest_ram_pct = ram
        if self.is_recording:
            self.cpu_samples_1hz.append(cpu)
            self.ram_samples_1hz.append(ram)

    def on_human_state(self, msg):
        val = msg.data.strip().upper()
        if val:
            self.current_human_state = val

    def on_human_nav_mode(self, msg):
        val = msg.data.strip().upper()
        if val:
            self.current_human_nav_mode = val

    def on_human_info(self, msg):
        """Parse JSON telemetri YOLO dari human_awareness_node (/human_info)."""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        self.has_human_info = True
        self.last_human_info_wall = time.time()
        try:
            self.latest_human_persons = int(data.get('persons', 0) or 0)
        except Exception:
            self.latest_human_persons = 0
        dist = data.get('distance_m', None)
        self.latest_human_dist = float(dist) if dist is not None else float('nan')
        conf = data.get('confidence', None)
        self.latest_human_conf = float(conf) if conf is not None else float('nan')
        act = data.get('activity', 'NONE')
        self.latest_human_activity = str(act) if act else 'NONE'
        inf_ms = data.get('infer_ms', None)
        self.latest_yolo_infer_ms = float(inf_ms) if inf_ms is not None else float('nan')
        fps = data.get('fps', None)
        self.latest_yolo_fps = float(fps) if fps is not None else float('nan')

    def on_cmd_vel(self, msg):
        now = time.time()
        self.current_cmd_v = float(msg.linear.x)
        self.current_cmd_w = float(msg.angular.z)
        if self.is_recording:
            if self._last_cmd_vel_wall is not None:
                dt = now - self._last_cmd_vel_wall
                # Hanya catat interval saat DWB aktif mengirim perintah (< 0.5s), abaikan jeda antar-leg
                if 0.005 <= dt <= 0.5:
                    self.cmd_vel_dts.append(dt)
            self._last_cmd_vel_wall = now

    def on_cmd_vel_safe(self, msg):
        now = time.time()
        self.current_safe_v = float(msg.linear.x)
        self.current_safe_w = float(msg.angular.z)
        if self.is_recording:
            if self._last_cmd_safe_wall is not None:
                dt = now - self._last_cmd_safe_wall
                if 0.005 <= dt <= 0.5:
                    self.cmd_safe_dts.append(dt)
            self._last_cmd_safe_wall = now

    def on_amcl_pose(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.latest_amcl_x = float(p.x)
        self.latest_amcl_y = float(p.y)
        self.latest_amcl_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.has_amcl = True

    def on_plan(self, msg):
        """
        Kunci jalur global referensi A* (/plan) per leg misi (pergi / pulang).
        Nav2 BT melakukan replanning tiap 0.5 Hz sehingga /plan makin pendek saat robot maju.
        Kita hanya mengganti referensi jika:
          - Perekaman belum mulai (ambil /plan terbaru pra-jalan), ATAU
          - Titik akhir goal berpindah > 1.0 m (leg baru, misal rute pulang), ATAU
          - Jalur untuk leg yang sama lebih panjang (jalur awal penuh belum terkunci).
        """
        pts = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
        if len(pts) < 2:
            return

        new_len = polyline_length(pts)
        new_goal = pts[-1]

        if not self.is_recording:
            self.leg_plans = [{'pts': pts, 'length': new_len, 'goal': new_goal}]
            self.current_leg_idx = 0
            return

        if not self.leg_plans:
            self.leg_plans.append({'pts': pts, 'length': new_len, 'goal': new_goal})
            self.current_leg_idx = 0
            self.get_logger().info(f"📍 Global Path Leg #1 dikunci: {len(pts)} titik ({new_len:.2f} m)")
            return

        cur_leg = self.leg_plans[self.current_leg_idx]
        goal_shift = math.hypot(new_goal[0] - cur_leg['goal'][0], new_goal[1] - cur_leg['goal'][1])

        if goal_shift > 1.0:
            self.leg_plans.append({'pts': pts, 'length': new_len, 'goal': new_goal})
            self.current_leg_idx = len(self.leg_plans) - 1
            self.get_logger().info(
                f"📍 Global Path Leg #{self.current_leg_idx + 1} dikunci (goal berpindah {goal_shift:.2f} m): "
                f"{len(pts)} titik ({new_len:.2f} m)"
            )
        elif new_len > cur_leg['length'] + 0.5:
            # Perbarui hanya jika mendapat jalur awal lebih lengkap untuk leg yang sama
            self.leg_plans[self.current_leg_idx] = {'pts': pts, 'length': new_len, 'goal': new_goal}

    def on_scan(self, msg):
        self.has_filtered_scan = True
        self._process_scan(msg, min_valid_r=msg.range_min)

    def on_scan_raw(self, msg):
        # Fallback hanya jika /scan_filtered benar-benar tidak tersedia setelah robot mulai jalan > 1s
        if self.has_filtered_scan:
            return
        if self.is_recording and self.start_wall_time is not None and (time.time() - self.start_wall_time) > 1.0:
            # Pada /scan mentah, abaikan pantulan tiang sasis (< 0.32 m) agar tidak false collision
            self._process_scan(msg, min_valid_r=max(0.32, msg.range_min))

    def _process_scan(self, msg, min_valid_r=0.05):
        """Hitung jarak terpendek dari sasis robot ke rintangan/manusia (Minimum Clearance)."""
        valid_ranges = [
            r for r in msg.ranges
            if math.isfinite(r) and min_valid_r < r < msg.range_max
        ]
        if valid_ranges:
            min_r = min(valid_ranges)
            clearance = max(0.0, min_r - self.robot_radius)
            self.latest_clearance = clearance

    def on_odom(self, msg):
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        qx = float(msg.pose.pose.orientation.x)
        qy = float(msg.pose.pose.orientation.y)
        qz = float(msg.pose.pose.orientation.z)
        qw = float(msg.pose.pose.orientation.w)
        yaw = quaternion_to_yaw(qx, qy, qz, qw)

        v_lin_raw = float(msg.twist.twist.linear.x)
        v_ang_raw = float(msg.twist.twist.angular.z)

        # Filter spike jitter serial encoder (> 1.0 m/s atau > 3.0 rad/s mustahil untuk AMR ini)
        if not math.isfinite(v_lin_raw) or abs(v_lin_raw) > 1.0:
            v_lin = self.last_valid_v_lin
            if self.is_recording:
                self.encoder_spike_count += 1
        else:
            v_lin = v_lin_raw
            self.last_valid_v_lin = v_lin

        if not math.isfinite(v_ang_raw) or abs(v_ang_raw) > 3.0:
            v_ang = self.last_valid_v_ang
        else:
            v_ang = v_ang_raw
            self.last_valid_v_ang = v_ang

        now = time.time()

        # Trigger mulai rekam otomatis saat robot mulai jalan
        if not self.is_recording:
            if abs(v_lin) > 0.01 or abs(v_ang) > 0.05 or abs(self.current_cmd_v) > 0.01:
                self.is_recording = True
                self.start_wall_time = now
                self.start_dt_str = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                cpu, ram = self.sys_mon.sample()
                self.latest_cpu_pct = cpu
                self.latest_ram_pct = ram
                self.cpu_samples_1hz.append(cpu)
                self.ram_samples_1hz.append(ram)
                self.get_logger().info(f"🚀 [START DETEKSI] {self.start_dt_str} — Robot mulai bergerak! Perekaman dimulai...")

        if not self.is_recording:
            return

        t_rel = now - self.start_wall_time
        self.end_wall_time = now
        self.end_dt_str = datetime.now().strftime('%Y-%m-%d %H:%M:%S')

        # Cek kesegaran /human_info (anggap stale jika > 2.0 detik tidak update)
        human_info_fresh = self.has_human_info and ((now - self.last_human_info_wall) <= 2.0)

        # Rekam sampel data
        self.timestamps.append(t_rel)
        self.pos_x.append(x)
        self.pos_y.append(y)
        self.yaw.append(yaw)
        self.amcl_x.append(self.latest_amcl_x)
        self.amcl_y.append(self.latest_amcl_y)
        self.amcl_yaw.append(self.latest_amcl_yaw)
        self.vel_linear.append(v_lin)
        self.vel_angular.append(v_ang)
        self.cmd_linear.append(self.current_cmd_v)
        self.cmd_angular.append(self.current_cmd_w)
        self.safe_linear.append(self.current_safe_v)
        self.safe_angular.append(self.current_safe_w)
        self.human_states.append(self.current_human_state)
        self.human_nav_modes.append(self.current_human_nav_mode)
        self.min_clearances.append(self.latest_clearance)
        self.cpu_series.append(self.latest_cpu_pct)
        self.ram_series.append(self.latest_ram_pct)
        self.leg_indices.append(self.current_leg_idx)

        self.human_persons_series.append(self.latest_human_persons if human_info_fresh else 0)
        self.human_dist_series.append(self.latest_human_dist if human_info_fresh else float('nan'))
        self.human_conf_series.append(self.latest_human_conf if human_info_fresh else float('nan'))
        self.human_activity_series.append(self.latest_human_activity if human_info_fresh else "NONE")
        self.yolo_infer_ms_series.append(self.latest_yolo_infer_ms if human_info_fresh else float('nan'))
        self.yolo_fps_series.append(self.latest_yolo_fps if human_info_fresh else float('nan'))

    def _compute_min_dists_to_plan(self, pts_list, plan_pts):
        """Hitung array jarak terdekat tiap titik (x, y) ke polyline plan_pts."""
        if not pts_list or not plan_pts:
            return np.array([], dtype=np.float64)
        pts = np.array(pts_list, dtype=np.float64)
        gpts = np.array(plan_pts, dtype=np.float64)
        if len(pts) > 1500:
            step = max(1, len(pts) // 1500)
            pts = pts[::step]
        if len(gpts) > 1000:
            step_g = max(1, len(gpts) // 1000)
            gpts = gpts[::step_g]
        diffs = pts[:, None, :] - gpts[None, :, :]
        dists = np.sqrt(np.sum(diffs * diffs, axis=2))
        return np.min(dists, axis=1)

    def _compute_multileg_path_deviation(self, xs, ys):
        """
        Hitung rata-rata Path Deviation (Persamaan 31) terhadap jalur global A*
        per leg misi (sehingga rute PP multi-leg tidak tercampur dan tidak mengecil).
        """
        if not self.leg_plans or len(xs) == 0:
            return float('nan')

        all_min_dists = []
        n_legs = len(self.leg_plans)
        for leg_id in range(n_legs):
            leg_pts = []
            for x, y, lidx in zip(xs, ys, self.leg_indices):
                # Sampel awal sebelum /plan pertama masuk diasosiasikan ke leg 0
                eff_idx = 0 if lidx < 0 else lidx
                if eff_idx == leg_id and not (math.isnan(x) or math.isnan(y)):
                    leg_pts.append((x, y))
            if leg_pts:
                d_arr = self._compute_min_dists_to_plan(leg_pts, self.leg_plans[leg_id]['pts'])
                if len(d_arr) > 0:
                    all_min_dists.append(d_arr)

        if not all_min_dists:
            return float('nan')
        combined = np.concatenate(all_min_dists)
        return float(np.mean(combined))

    def _compute_per_state_summary(self):
        """Hitung ringkasan durasi, kecepatan, dan clearance per state FSM (untuk Subbab 4.4)."""
        n = len(self.timestamps)
        if n < 2:
            return {}
        dts = [max(0.0, self.timestamps[i] - self.timestamps[i - 1]) for i in range(1, n)]
        dts.append(dts[-1] if dts else 0.02)
        total_t = max(sum(dts), 1e-6)

        summary = {}
        for st_name in ('NORMAL', 'REDUCED_SPEED', 'SAFE_STOP'):
            idxs = [i for i, s in enumerate(self.human_states) if s == st_name]
            if not idxs:
                summary[st_name] = {
                    'dur_s': 0.0, 'pct': 0.0,
                    'v_mean': float('nan'), 'v_med': float('nan'),
                    'v_cmd_mean': float('nan'), 'v_safe_mean': float('nan'),
                    'clr_min': float('nan'), 'clr_med': float('nan'),
                }
                continue
            dur = sum(dts[i] for i in idxs)
            vs = [abs(self.vel_linear[i]) for i in idxs]
            vcmds = [abs(self.cmd_linear[i]) for i in idxs]
            vsafes = [abs(self.safe_linear[i]) for i in idxs]
            clrs = [self.min_clearances[i] for i in idxs]
            summary[st_name] = {
                'dur_s': dur,
                'pct': 100.0 * dur / total_t,
                'v_mean': float(np.mean(vs)),
                'v_med': float(np.median(vs)),
                'v_cmd_mean': float(np.mean(vcmds)),
                'v_safe_mean': float(np.mean(vsafes)),
                'clr_min': float(np.min(clrs)),
                'clr_med': float(np.median(clrs)),
            }

        # Durasi khusus mode BYPASS_HUMAN & WAIT_HUMAN
        bypass_dur = sum(dts[i] for i, m in enumerate(self.human_nav_modes) if m == 'BYPASS_HUMAN')
        wait_dur = sum(dts[i] for i, m in enumerate(self.human_nav_modes) if m == 'WAIT_HUMAN')
        transitions = sum(1 for i in range(1, n) if self.human_states[i] != self.human_states[i - 1])

        summary['_meta'] = {
            'bypass_dur_s': bypass_dur,
            'wait_dur_s': wait_dur,
            'state_transitions': transitions,
        }
        return summary

    def calculate_metrics(self):
        """Menghitung 7 metrik evaluasi kinerja navigasi + siklus 3 lapis + CPU/RAM + YOLO."""
        n = len(self.timestamps)
        if n < 5:
            return None

        # 1. Travel Time (Persamaan 27)
        travel_time = self.timestamps[-1] - self.timestamps[0]

        # 2. Path Length (Persamaan 26)
        path_length = 0.0
        for i in range(1, n):
            dx = self.pos_x[i] - self.pos_x[i - 1]
            dy = self.pos_y[i] - self.pos_y[i - 1]
            path_length += math.sqrt(dx * dx + dy * dy)

        # 3. Path Smoothness (Persamaan 28)
        smoothness = 0.0
        for i in range(1, n):
            dyaw = abs(normalize_angle(self.yaw[i] - self.yaw[i - 1]))
            smoothness += dyaw

        # 4. Minimum Clearance Global & Human-Specific (Persamaan 30)
        min_clearance = min(self.min_clearances) if self.min_clearances else 0.0
        med_clearance = float(np.median(self.min_clearances)) if self.min_clearances else 0.0
        red_clrs = [c for c, st in zip(self.min_clearances, self.human_states) if st == 'REDUCED_SPEED']
        stop_clrs = [c for c, st in zip(self.min_clearances, self.human_states) if st == 'SAFE_STOP']
        min_clr_reduced = min(red_clrs) if red_clrs else float('nan')
        min_clr_stop = min(stop_clrs) if stop_clrs else float('nan')

        # 5. Path Deviation berbasis /amcl_pose vs /plan multi-leg (Persamaan 31)
        amcl_path_dev = self._compute_multileg_path_deviation(self.amcl_x, self.amcl_y)
        odom_path_dev = self._compute_multileg_path_deviation(self.pos_x, self.pos_y)
        path_deviation = amcl_path_dev if not math.isnan(amcl_path_dev) else (
            odom_path_dev if not math.isnan(odom_path_dev) else float('nan')
        )

        # 6. Stabilitas Siklus 3 Lapisan Kontrol (Persamaan 29 & Subbab 3.5.2)
        dts = [self.timestamps[i] - self.timestamps[i - 1] for i in range(1, n)]
        avg_dt_ms = (sum(dts) / len(dts)) * 1000.0 if dts else 20.0
        freq_hz = (1000.0 / avg_dt_ms) if avg_dt_ms > 0 else 50.0

        dwb_cycle_ms = float(np.mean(self.cmd_vel_dts) * 1000.0) if self.cmd_vel_dts else float('nan')
        dwb_freq_hz = (1000.0 / dwb_cycle_ms) if (not math.isnan(dwb_cycle_ms) and dwb_cycle_ms > 0) else float('nan')

        avc_cycle_ms = float(np.mean(self.cmd_safe_dts) * 1000.0) if self.cmd_safe_dts else float('nan')
        avc_freq_hz = (1000.0 / avc_cycle_ms) if (not math.isnan(avc_cycle_ms) and avc_cycle_ms > 0) else float('nan')

        # 7. Beban CPU & RAM Jetson (1 Hz)
        cpu_arr = np.array(self.cpu_samples_1hz if self.cpu_samples_1hz else self.cpu_series, dtype=np.float64)
        ram_arr = np.array(self.ram_samples_1hz if self.ram_samples_1hz else self.ram_series, dtype=np.float64)
        cpu_mean = float(np.mean(cpu_arr)) if len(cpu_arr) else 0.0
        cpu_std = float(np.std(cpu_arr)) if len(cpu_arr) else 0.0
        cpu_max = float(np.max(cpu_arr)) if len(cpu_arr) else 0.0
        ram_mean = float(np.mean(ram_arr)) if len(ram_arr) else 0.0

        # 8. Ringkasan Deteksi YOLO (/human_info) untuk analisis variasi pencahayaan pagi/siang/malam
        valid_confs = [c for c in self.human_conf_series if not math.isnan(c)]
        valid_infers = [v for v in self.yolo_infer_ms_series if not math.isnan(v)]
        valid_fps = [v for v in self.yolo_fps_series if not math.isnan(v)]
        yolo_conf_mean = float(np.mean(valid_confs)) if valid_confs else float('nan')
        yolo_conf_std = float(np.std(valid_confs)) if valid_confs else float('nan')
        yolo_conf_min = float(np.min(valid_confs)) if valid_confs else float('nan')
        yolo_infer_mean = float(np.mean(valid_infers)) if valid_infers else float('nan')
        yolo_fps_mean = float(np.mean(valid_fps)) if valid_fps else float('nan')

        # Status Keberhasilan (clearance > 0.05m)
        is_success = min_clearance > 0.05
        success_str = "BERHASIL (Goal Reached, Tanpa Tabrakan)" if is_success else "GAGAL (Terdeteksi Benturan)"

        # Kecepatan Rata-rata, Median & Puncak (sudah bersih dari spike serial encoder)
        v_abs = np.abs(self.vel_linear)
        avg_v = float(np.mean(v_abs))
        med_v = float(np.median(v_abs))
        max_v = float(np.max(v_abs))

        per_state = self._compute_per_state_summary()

        return {
            'mode': self.mode,
            'skenario': self.skenario,
            'waktu': self.waktu,
            'lux': self.lux,
            'label': self.label,
            'start_dt': self.start_dt_str or datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
            'end_dt': self.end_dt_str or datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
            'is_success': is_success,
            'success_status': success_str,
            'path_length_m': path_length,
            'travel_time_s': travel_time,
            'smoothness_rad': smoothness,
            'avg_cycle_ms': avg_dt_ms,
            'frequency_hz': freq_hz,
            'dwb_cycle_ms': dwb_cycle_ms,
            'dwb_freq_hz': dwb_freq_hz,
            'avc_cycle_ms': avc_cycle_ms,
            'avc_freq_hz': avc_freq_hz,
            'min_clearance_m': min_clearance,
            'med_clearance_m': med_clearance,
            'min_clr_reduced_m': min_clr_reduced,
            'min_clr_stop_m': min_clr_stop,
            'path_deviation_m': path_deviation,
            'amcl_path_dev_m': amcl_path_dev,
            'n_legs': len(self.leg_plans),
            'has_amcl': self.has_amcl,
            'cpu_mean_pct': cpu_mean,
            'cpu_std_pct': cpu_std,
            'cpu_max_pct': cpu_max,
            'ram_mean_pct': ram_mean,
            'avg_velocity_mps': avg_v,
            'med_velocity_mps': med_v,
            'max_velocity_mps': max_v,
            'encoder_spikes_filtered': self.encoder_spike_count,
            'yolo_conf_mean': yolo_conf_mean,
            'yolo_conf_std': yolo_conf_std,
            'yolo_conf_min': yolo_conf_min,
            'yolo_infer_mean_ms': yolo_infer_mean,
            'yolo_fps_mean': yolo_fps_mean,
            'per_state': per_state,
            'total_samples': n
        }

    def save_results(self):
        metrics = self.calculate_metrics()
        if not metrics:
            self.get_logger().warn("⚠️ Sampel data terlalu sedikit (< 5 sampel), hasil tidak disimpan.")
            return

        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        waktu_tag = f"_{self.waktu}" if self.waktu and self.waktu != 'umum' else ""
        prefix = f"eval_{self.mode.lower()}_{self.skenario}{waktu_tag}_{self.label}_{ts_str}"

        csv_path = os.path.join(self.out_dir, f"{prefix}.csv")
        png_path = os.path.join(self.out_dir, f"{prefix}.png")

        lux_str = f"{metrics['lux']:.1f} lux" if metrics['lux'] is not None else "N/A"
        red_str = f"{metrics['min_clr_reduced_m']:.3f} m" if not math.isnan(metrics['min_clr_reduced_m']) else "N/A"
        stop_str = f"{metrics['min_clr_stop_m']:.3f} m" if not math.isnan(metrics['min_clr_stop_m']) else "N/A"
        if not math.isnan(metrics['amcl_path_dev_m']):
            amcl_dev_str = f"{metrics['amcl_path_dev_m']:.3f} m (AMCL map, {metrics['n_legs']} leg)"
        elif not math.isnan(metrics['path_deviation_m']):
            amcl_dev_str = f"{metrics['path_deviation_m']:.3f} m (Odom fallback, {metrics['n_legs']} leg)"
        else:
            amcl_dev_str = "N/A (/plan atau /amcl_pose tidak diterima)"

        dwb_str = (
            f"{metrics['dwb_cycle_ms']:.2f} ms ({metrics['dwb_freq_hz']:.1f} Hz)"
            if not math.isnan(metrics['dwb_cycle_ms']) else "N/A"
        )
        avc_str = (
            f"{metrics['avc_cycle_ms']:.2f} ms ({metrics['avc_freq_hz']:.1f} Hz)"
            if not math.isnan(metrics['avc_cycle_ms']) else "N/A"
        )
        if not math.isnan(metrics['yolo_infer_mean_ms']):
            if not math.isnan(metrics['yolo_conf_mean']):
                conf_part = (
                    f"Conf {metrics['yolo_conf_mean']:.3f} ± {metrics['yolo_conf_std']:.3f} "
                    f"(Min {metrics['yolo_conf_min']:.3f})"
                )
            else:
                conf_part = "Conf N/A (tanpa target koridor)"
            yolo_str = f"{conf_part} | Infer {metrics['yolo_infer_mean_ms']:.1f} ms | {metrics['yolo_fps_mean']:.1f} FPS"
        else:
            yolo_str = "N/A (/human_info tidak aktif)"

        ps = metrics['per_state']
        meta = ps.get('_meta', {'bypass_dur_s': 0.0, 'wait_dur_s': 0.0, 'state_transitions': 0})

        def _fmt_state_line(st_key):
            s = ps.get(st_key)
            if not s or s['dur_s'] <= 0.0:
                return f"{st_key:<13}: 0.00 s (0.0%)"
            return (
                f"{st_key:<13}: {s['dur_s']:6.2f} s ({s['pct']:5.1f}%) | "
                f"V_act={s['v_mean']:.3f} (med {s['v_med']:.3f}) | "
                f"V_cmd={s['v_cmd_mean']:.3f} | V_safe={s['v_safe_mean']:.3f} m/s | "
                f"Clr_min={s['clr_min']:.3f} m"
            )

        # 1. Simpan CSV
        with open(csv_path, 'w', encoding='utf-8') as f:
            f.write("# ============================================================\n")
            f.write("# EVALUASI KINERJA NAVIGASI SKRIPSI AMR-01 (v3)\n")
            f.write(f"# Mode             : {metrics['mode']}\n")
            f.write(f"# Skenario         : {metrics['skenario']}\n")
            f.write(f"# Sesi Waktu       : {metrics['waktu'].upper()}\n")
            f.write(f"# Intensitas Cahaya: {lux_str}\n")
            f.write(f"# Label            : {metrics['label']}\n")
            f.write(f"# Waktu Mulai      : {metrics['start_dt']}\n")
            f.write(f"# Waktu Selesai    : {metrics['end_dt']}\n")
            f.write(f"# 1. Status/Succ   : {metrics['success_status']}\n")
            f.write(f"# 2. Path Length   : {metrics['path_length_m']:.3f} m\n")
            f.write(f"# 3. Travel Time   : {metrics['travel_time_s']:.2f} s\n")
            f.write(f"# 4. Smoothness    : {metrics['smoothness_rad']:.3f} rad\n")
            f.write(f"# 5. Siklus Odom   : {metrics['avg_cycle_ms']:.2f} ms ({metrics['frequency_hz']:.1f} Hz)\n")
            f.write(f"#    Siklus DWB    : {dwb_str} | Siklus AVC: {avc_str}\n")
            f.write(f"# 6. Min Clear Glob: {metrics['min_clearance_m']:.3f} m (Median {metrics['med_clearance_m']:.3f} m)\n")
            f.write(f"#    Min Clr REDUC : {red_str} | Min Clr STOP: {stop_str}\n")
            f.write(f"# 7. Path Dev AMCL : {amcl_dev_str}\n")
            f.write(f"# 8. CPU Jetson    : {metrics['cpu_mean_pct']:.1f} ± {metrics['cpu_std_pct']:.1f}% (Max {metrics['cpu_max_pct']:.1f}%) | RAM: {metrics['ram_mean_pct']:.1f}%\n")
            f.write(f"# 9. Persepsi YOLO : {yolo_str}\n")
            f.write(f"#    Transisi FSM  : {meta['state_transitions']} kali | WAIT_HUMAN: {meta['wait_dur_s']:.2f} s | BYPASS_HUMAN: {meta['bypass_dur_s']:.2f} s\n")
            f.write(f"#    {_fmt_state_line('NORMAL')}\n")
            f.write(f"#    {_fmt_state_line('REDUCED_SPEED')}\n")
            f.write(f"#    {_fmt_state_line('SAFE_STOP')}\n")
            f.write(f"# (Tambahan) V_avg : {metrics['avg_velocity_mps']:.3f} m/s | V_med: {metrics['med_velocity_mps']:.3f} m/s | V_max: {metrics['max_velocity_mps']:.3f} m/s (spike filtered: {metrics['encoder_spikes_filtered']})\n")
            f.write("# ============================================================\n")
            f.write(
                "time_s,pos_x,pos_y,yaw_deg,amcl_x,amcl_y,amcl_yaw_deg,"
                "v_actual,w_actual,v_cmd,w_cmd,v_safe,w_safe,"
                "human_state,human_nav_mode,clearance_m,cpu_pct,ram_pct,"
                "human_persons,human_dist_m,human_conf,human_activity,yolo_infer_ms,yolo_fps\n"
            )

            for i in range(len(self.timestamps)):
                ax_s = f"{self.amcl_x[i]:.4f}" if not math.isnan(self.amcl_x[i]) else ""
                ay_s = f"{self.amcl_y[i]:.4f}" if not math.isnan(self.amcl_y[i]) else ""
                ayaw_s = f"{math.degrees(self.amcl_yaw[i]):.2f}" if not math.isnan(self.amcl_yaw[i]) else ""
                hdist_s = f"{self.human_dist_series[i]:.2f}" if not math.isnan(self.human_dist_series[i]) else ""
                hconf_s = f"{self.human_conf_series[i]:.3f}" if not math.isnan(self.human_conf_series[i]) else ""
                yinf_s = f"{self.yolo_infer_ms_series[i]:.1f}" if not math.isnan(self.yolo_infer_ms_series[i]) else ""
                yfps_s = f"{self.yolo_fps_series[i]:.1f}" if not math.isnan(self.yolo_fps_series[i]) else ""

                f.write(
                    f"{self.timestamps[i]:.3f},"
                    f"{self.pos_x[i]:.4f},"
                    f"{self.pos_y[i]:.4f},"
                    f"{math.degrees(self.yaw[i]):.2f},"
                    f"{ax_s},{ay_s},{ayaw_s},"
                    f"{self.vel_linear[i]:.3f},"
                    f"{self.vel_angular[i]:.3f},"
                    f"{self.cmd_linear[i]:.3f},"
                    f"{self.cmd_angular[i]:.3f},"
                    f"{self.safe_linear[i]:.3f},"
                    f"{self.safe_angular[i]:.3f},"
                    f"{self.human_states[i]},"
                    f"{self.human_nav_modes[i]},"
                    f"{self.min_clearances[i]:.3f},"
                    f"{self.cpu_series[i]:.1f},"
                    f"{self.ram_series[i]:.1f},"
                    f"{self.human_persons_series[i]},"
                    f"{hdist_s},{hconf_s},"
                    f"{self.human_activity_series[i]},"
                    f"{yinf_s},{yfps_s}\n"
                )

        # 2. Gambar Grafik Profil Publikasi Skripsi (300 DPI)
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 12), dpi=300)

        t_arr = np.array(self.timestamps)
        v_arr = np.array(self.vel_linear)
        c_arr = np.array(self.min_clearances)

        # Subplot 1: Profil Kecepatan Translasi + /cmd_vel vs /cmd_vel_safe + Shading Warna State FSM
        ax1.plot(t_arr, self.cmd_linear, color='#ff7f0e', linestyle='--', linewidth=1.3, alpha=0.65, label='Target /cmd_vel DWB (m/s)')
        ax1.plot(t_arr, self.safe_linear, color='#9467bd', linestyle='-.', linewidth=1.5, alpha=0.85, label='Batas /cmd_vel_safe Adaptif (m/s)')
        ax1.plot(t_arr, v_arr, color='#1f77b4', linewidth=2.0, label='Kecepatan Aktual v (m/s)')
        ax1.axhline(0.45, color='gray', linestyle=':', label='Batas Nominal (0.45 m/s)')
        ax1.axhline(0.20, color='#e69138', linestyle=':', alpha=0.8, label='Batas REDUCED (0.20 m/s)')

        colors = {'NORMAL': '#2ca02c', 'REDUCED_SPEED': '#ffbb78', 'SAFE_STOP': '#d62728'}
        alpha_map = {'NORMAL': 0.10, 'REDUCED_SPEED': 0.25, 'SAFE_STOP': 0.30}

        cur_state = None
        state_start = t_arr[0]
        for idx in range(len(t_arr)):
            st = self.human_states[idx]
            if st != cur_state:
                if cur_state is not None:
                    ax1.axvspan(state_start, t_arr[idx], color=colors.get(cur_state, 'gray'), alpha=alpha_map.get(cur_state, 0.15))
                cur_state = st
                state_start = t_arr[idx]
        if cur_state is not None:
            ax1.axvspan(state_start, t_arr[-1], color=colors.get(cur_state, 'gray'), alpha=alpha_map.get(cur_state, 0.15))

        ax1.set_title(
            f"Profil Kecepatan Navigasi ({self.mode} - {self.skenario} | {self.waktu.upper()} | {lux_str} | {metrics['start_dt']})",
            fontsize=10.5, fontweight='bold'
        )
        ax1.set_xlabel('Waktu (detik)', fontsize=10)
        ax1.set_ylabel('Kecepatan Linear (m/s)', fontsize=10)
        ax1.grid(True, linestyle='--', alpha=0.6)
        ax1.legend(loc='upper right', fontsize=8)

        # Subplot 2: Minimum Clearance
        ax2.plot(t_arr, c_arr, color='#2ca02c', linewidth=2.0, label='Jarak Aman Minimum (m)')
        ax2.axhline(metrics['min_clearance_m'], color='red', linestyle='--', label=f"Min Clearance Global: {metrics['min_clearance_m']:.2f} m")
        ax2.axhline(0.50, color='darkred', linestyle=':', alpha=0.7, label='Batas Keselamatan Manusia (0.50 m)')
        ax2.set_title('Jarak Aman ke Rintangan / Pekerja (Clearance)', fontsize=12, fontweight='bold')
        ax2.set_xlabel('Waktu (detik)', fontsize=10)
        ax2.set_ylabel('Jarak Fisik (meter)', fontsize=10)
        ax2.grid(True, linestyle='--', alpha=0.6)
        ax2.legend(loc='upper right', fontsize=8)

        # Subplot 3: Trajektori Lintasan 2D (tampilkan semua leg Global Path A* + AMCL map)
        for idx_leg, leg in enumerate(self.leg_plans):
            gx = [p[0] for p in leg['pts']]
            gy = [p[1] for p in leg['pts']]
            lbl = 'Global Path (A*)' if idx_leg == 0 else None
            ax3.plot(gx, gy, color='black', linestyle='--', linewidth=1.5, alpha=0.7, label=lbl)

        valid_amcl = [(x, y) for x, y in zip(self.amcl_x, self.amcl_y) if not (math.isnan(x) or math.isnan(y))]
        if len(valid_amcl) > 5:
            ax_pts = [p[0] for p in valid_amcl]
            ay_pts = [p[1] for p in valid_amcl]
            ax3.plot(ax_pts, ay_pts, color='#1f77b4', linewidth=2.2, label=f"Lintasan AMCL map ({self.mode})")
            ax3.scatter([ax_pts[0]], [ay_pts[0]], color='green', s=80, marker='o', label='Start')
            ax3.scatter([ax_pts[-1]], [ay_pts[-1]], color='red', s=80, marker='X', label='Goal')
            ax3.set_title('Rekonstruksi Lintasan 2D Frame Map (/amcl_pose vs /plan)', fontsize=12, fontweight='bold')
        else:
            ax3.plot(self.pos_x, self.pos_y, color='#1f77b4', linewidth=2.2, label=f"Lintasan Odometri ({self.mode})")
            ax3.scatter([self.pos_x[0]], [self.pos_y[0]], color='green', s=80, marker='o', label='Start')
            ax3.scatter([self.pos_x[-1]], [self.pos_y[-1]], color='red', s=80, marker='X', label='Goal')
            ax3.set_title('Rekonstruksi Lintasan 2D (Odometri)', fontsize=12, fontweight='bold')
        ax3.set_xlabel('Koordinat X (meter)', fontsize=10)
        ax3.set_ylabel('Koordinat Y (meter)', fontsize=10)
        ax3.axis('equal')
        ax3.grid(True, linestyle='--', alpha=0.6)
        ax3.legend(loc='best', fontsize=8)

        plt.tight_layout()
        plt.savefig(png_path, dpi=300)
        plt.close()

        # Cetak Ringkasan di Terminal
        print("\n" + "=" * 76)
        print(f"🎉 PENGUJIAN SELESAI: {self.mode} | {self.skenario} | Sesi: {self.waktu.upper()} | {self.label}")
        print(f"🕒 Waktu Pengujian : {metrics['start_dt']} s.d. {metrics['end_dt']} | Cahaya: {lux_str}")
        print("=" * 76)
        print(f"🎯 1. Tingkat Keberhasilan (Success)     : {metrics['success_status']}")
        print(f"📏 2. Jarak Tempuh (Path Length)         : {metrics['path_length_m']:.3f} meter")
        print(f"⏱️  3. Waktu Tempuh (Travel Time)         : {metrics['travel_time_s']:.2f} detik")
        print(f"🌊 4. Kehalusan Lintasan (Smoothness)    : {metrics['smoothness_rad']:.3f} radian")
        print(f"📡 5. Stabilitas Siklus Kontrol:")
        print(f"      - Odometri (/odom, target 50 Hz)   : {metrics['avg_cycle_ms']:.2f} ms (~{metrics['frequency_hz']:.1f} Hz)")
        print(f"      - DWB Controller (/cmd_vel, 8 Hz)  : {dwb_str}")
        print(f"      - Adaptive Vel (/cmd_vel_safe,20Hz): {avc_str}")
        print(f"🛡️  6. Min Clearance Global               : {metrics['min_clearance_m']:.3f} meter (Median {metrics['med_clearance_m']:.3f} m)")
        print(f"      Human Clearance REDUCED / STOP     : {red_str} / {stop_str}")
        print(f"📐 7. Path Deviation (/amcl_pose vs plan): {amcl_dev_str}")
        print(f"💻 8. Beban CPU & RAM Jetson             : CPU {metrics['cpu_mean_pct']:.1f} ± {metrics['cpu_std_pct']:.1f}% (Max {metrics['cpu_max_pct']:.1f}%) | RAM {metrics['ram_mean_pct']:.1f}%")
        print(f"👁️  9. Persepsi YOLO (/human_info)        : {yolo_str}")
        print(f"🚦    Transisi FSM / WAIT / BYPASS       : {meta['state_transitions']} kali | {meta['wait_dur_s']:.2f} s | {meta['bypass_dur_s']:.2f} s")
        print("      " + _fmt_state_line('NORMAL'))
        print("      " + _fmt_state_line('REDUCED_SPEED'))
        print("      " + _fmt_state_line('SAFE_STOP'))
        print("-" * 76)
        print(f"⚡ Kecepatan Rata-rata / Median / Puncak : {metrics['avg_velocity_mps']:.3f} / {metrics['med_velocity_mps']:.3f} / {metrics['max_velocity_mps']:.3f} m/s (spike disaring: {metrics['encoder_spikes_filtered']})")
        print(f"💾 File CSV tersimpan di                 : {csv_path}")
        print(f"🖼️  File PNG tersimpan di                 : {png_path}")
        print("=" * 76 + "\n")


def main():
    parser = argparse.ArgumentParser(description="Tool Evaluasi & Perekam Metrik Navigasi Skripsi AMR-01 (v3)")
    parser.add_argument('--mode', type=str, default='adaptif', choices=['adaptif', 'baseline'],
                        help="Mode pengujian: 'adaptif' (dengan human-aware) atau 'baseline' (DWB standar)")
    parser.add_argument('--skenario', type=str, default='manusia',
                        help="Nama skenario pengujian: statis / dinamis / manusia")
    parser.add_argument('--waktu', type=str, default='umum', choices=['pagi', 'siang', 'sore', 'malam', 'umum'],
                        help="Sesi waktu pengujian: pagi / siang / sore / malam / umum")
    parser.add_argument('--lux', type=float, default=None,
                        help="Intensitas cahaya ruangan dalam lux dari Lux Meter HP (opsional, misal --lux 274)")
    parser.add_argument('--label', type=str, default='uji_1',
                        help="Label pengujian (contoh: uji_1, uji_2, dst)")
    parser.add_argument('--robot-radius', type=float, default=0.29,
                        help="Radius footprint robot dalam meter (default: 0.29)")
    parser.add_argument('--outdir', type=str, default=None,
                        help="Direktori penyimpanan file CSV dan gambar PNG (default: <workspace>/hasil_data_pengujian_skripsi/pengujian_navigasi_fsm)")

    args = parser.parse_args()

    rclpy.init()
    node = EvaluasiNavigasiNode(
        mode=args.mode,
        skenario=args.skenario,
        label=args.label,
        waktu=args.waktu,
        lux=args.lux,
        out_dir=args.outdir,
        robot_radius=args.robot_radius,
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n🛑 Perekaman dihentikan oleh pengguna (Ctrl+C). Menyimpan hasil...")
    finally:
        node.save_results()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
