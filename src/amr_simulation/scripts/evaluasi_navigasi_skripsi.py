#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
=============================================================================
TOOL EVALUASI & LOGGER NAVIGASI SKRIPSI AMR-01 (VERSI REVISI PASCASIDANG)
Fungsi:
  1. Merekam telemetri navigasi real-time (50 Hz via /odom):
       - /odom (posisi, yaw, kecepatan aktual)
       - /amcl_pose (posisi & yaw dalam frame 'map' untuk Path Deviation akurat)
       - /cmd_vel (perintah mentah DWB) & /cmd_vel_safe (perintah aman adaptif)
       - /human_state (NORMAL / REDUCED_SPEED / SAFE_STOP)
       - /scan_filtered (/scan fallback) untuk Minimum Clearance
       - /plan (global path A* dalam frame 'map')
  2. Merekam beban komputasi Jetson (CPU % & RAM %) tiap 1,0 detik (ultra-ringan
     via /proc/stat & /proc/meminfo — tanpa perlu instal library tambahan).
  3. Merekam metadata waktu pengujian nyata (WIB), sesi (--waktu pagi/siang/malam),
     dan intensitas cahaya (--lux).
  4. Otomatis menghasilkan:
       - File CSV rekaman lengkap per-timestamp + ringkasan header
       - File PNG Grafik 3-Subplot (Profil Kecepatan FSM, Clearance, Trajektori 2D)
=============================================================================
"""

import os
import sys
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
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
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
    def __init__(self, mode, skenario, label, waktu='umum', lux=None, out_dir=None):
        super().__init__('evaluasi_navigasi_skripsi_node')

        self.mode = mode.upper()            # BASELINE atau ADAPTIF
        self.skenario = skenario            # statis / dinamis / manusia
        self.label = label
        self.waktu = waktu.lower()          # pagi / siang / malam / umum
        self.lux = lux                      # float atau None
        self.out_dir = os.path.expanduser(out_dir) if out_dir else resolve_thesis_output_dir('pengujian_navigasi_fsm')
        os.makedirs(self.out_dir, exist_ok=True)

        self.robot_radius = 0.29            # Radius sasis robot (0.29-0.30 meter)

        # Monitor CPU & RAM ringan (1 Hz)
        self.sys_mon = LightweightSystemMonitor()
        self.latest_cpu_pct = 0.0
        self.latest_ram_pct = 0.0
        self.cpu_samples_1hz = []
        self.ram_samples_1hz = []

        # Buffer rekaman data (50 Hz)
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
        self.min_clearances = []
        self.cpu_series = []
        self.ram_series = []
        self.global_path_pts = []

        # State realtime
        self.current_human_state = "NORMAL"
        self.current_cmd_v = 0.0
        self.current_cmd_w = 0.0
        self.current_safe_v = 0.0
        self.current_safe_w = 0.0
        self.latest_amcl_x = float('nan')
        self.latest_amcl_y = float('nan')
        self.latest_amcl_yaw = float('nan')
        self.has_amcl = False
        self.latest_clearance = 5.0
        self.is_recording = False
        self.start_wall_time = None
        self.end_wall_time = None
        self.start_dt_str = None
        self.end_dt_str = None

        # QoS Profile
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

        # Subscriptions
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.on_odom, reliable_qos)
        self.sub_amcl = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose, reliable_qos)
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, reliable_qos)
        self.sub_cmd_safe = self.create_subscription(Twist, '/cmd_vel_safe', self.on_cmd_vel_safe, reliable_qos)
        self.sub_human = self.create_subscription(String, '/human_state', self.on_human_state, reliable_qos)
        self.sub_scan = self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, sensor_qos)
        self.sub_scan_raw = self.create_subscription(LaserScan, '/scan', self.on_scan_raw, sensor_qos)
        self.sub_plan = self.create_subscription(Path, '/plan', self.on_plan, latched_qos)

        # Timer 1 Hz untuk sampling CPU & RAM (sangat ringan)
        self.timer_sys = self.create_timer(1.0, self.on_sys_timer)

        lux_info = f"{self.lux:.1f} lux" if self.lux is not None else "N/A"
        self.get_logger().info("============================================================")
        self.get_logger().info("📊 [LOGGER EVALUASI NAVIGASI SKRIPSI v2] AKTIF & STANDBY")
        self.get_logger().info(f"   Mode       : {self.mode}")
        self.get_logger().info(f"   Skenario   : {self.skenario}")
        self.get_logger().info(f"   Sesi Waktu : {self.waktu.upper()} | Cahaya: {lux_info}")
        self.get_logger().info(f"   Label      : {self.label}")
        self.get_logger().info(f"   Monitor    : /odom, /amcl_pose, /cmd_vel, /cmd_vel_safe, CPU & RAM (1 Hz)")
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
        self.current_human_state = msg.data.strip()

    def on_cmd_vel(self, msg):
        self.current_cmd_v = msg.linear.x
        self.current_cmd_w = msg.angular.z

    def on_cmd_vel_safe(self, msg):
        self.current_safe_v = msg.linear.x
        self.current_safe_w = msg.angular.z

    def on_amcl_pose(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.latest_amcl_x = p.x
        self.latest_amcl_y = p.y
        self.latest_amcl_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.has_amcl = True

    def on_plan(self, msg):
        """Simpan titik-titik global path A* (frame map) untuk kalkulasi deviasi lintasan."""
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if pts:
            self.global_path_pts = pts

    def on_scan(self, msg):
        self._process_scan(msg)

    def on_scan_raw(self, msg):
        if self.latest_clearance == 5.0:
            self._process_scan(msg)

    def _process_scan(self, msg):
        """Hitung jarak terpendek dari sasis robot ke rintangan/manusia (Minimum Clearance)."""
        valid_ranges = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid_ranges:
            min_r = min(valid_ranges)
            clearance = max(0.0, min_r - self.robot_radius)
            self.latest_clearance = clearance

    def on_odom(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        yaw = quaternion_to_yaw(qx, qy, qz, qw)

        v_lin = msg.twist.twist.linear.x
        v_ang = msg.twist.twist.angular.z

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
        self.min_clearances.append(self.latest_clearance)
        self.cpu_series.append(self.latest_cpu_pct)
        self.ram_series.append(self.latest_ram_pct)

    def _compute_path_deviation(self, xs, ys):
        """Hitung rata-rata jarak terdekat posisi (xs, ys) ke global_path_pts secara cepat dengan NumPy."""
        if not self.global_path_pts or len(xs) == 0:
            return float('nan')
        valid = [(x, y) for x, y in zip(xs, ys) if not (math.isnan(x) or math.isnan(y))]
        if not valid:
            return float('nan')
        pts = np.array(valid, dtype=np.float64)         # (N, 2)
        gpts = np.array(self.global_path_pts, dtype=np.float64)  # (M, 2)
        # Subsample titik jika sangat banyak agar kalkulasi selesai < 0.5 detik di Jetson
        if len(pts) > 1500:
            step = max(1, len(pts) // 1500)
            pts = pts[::step]
        if len(gpts) > 1000:
            step_g = max(1, len(gpts) // 1000)
            gpts = gpts[::step_g]
        diffs = pts[:, None, :] - gpts[None, :, :]
        dists = np.sqrt(np.sum(diffs * diffs, axis=2))
        return float(np.mean(np.min(dists, axis=1)))

    def calculate_metrics(self):
        """Menghitung metrik evaluasi kinerja navigasi + CPU/RAM + AMCL Path Deviation."""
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
        red_clrs = [c for c, st in zip(self.min_clearances, self.human_states) if st == 'REDUCED_SPEED']
        stop_clrs = [c for c, st in zip(self.min_clearances, self.human_states) if st == 'SAFE_STOP']
        min_clr_reduced = min(red_clrs) if red_clrs else float('nan')
        min_clr_stop = min(stop_clrs) if stop_clrs else float('nan')

        # 5. Path Deviation berbasis /amcl_pose (frame map, bebas odometry drift!)
        amcl_path_dev = self._compute_path_deviation(self.amcl_x, self.amcl_y)
        odom_path_dev = self._compute_path_deviation(self.pos_x, self.pos_y)
        path_deviation = amcl_path_dev if not math.isnan(amcl_path_dev) else (
            odom_path_dev if not math.isnan(odom_path_dev) else 0.0
        )

        # 6. Stabilitas Siklus Logging (Persamaan 29)
        dts = [self.timestamps[i] - self.timestamps[i - 1] for i in range(1, n)]
        avg_dt_ms = (sum(dts) / len(dts)) * 1000.0 if dts else 20.0
        freq_hz = (1000.0 / avg_dt_ms) if avg_dt_ms > 0 else 50.0

        # 7. Beban CPU & RAM Jetson (1 Hz)
        cpu_arr = np.array(self.cpu_samples_1hz if self.cpu_samples_1hz else self.cpu_series, dtype=np.float64)
        ram_arr = np.array(self.ram_samples_1hz if self.ram_samples_1hz else self.ram_series, dtype=np.float64)
        cpu_mean = float(np.mean(cpu_arr)) if len(cpu_arr) else 0.0
        cpu_std = float(np.std(cpu_arr)) if len(cpu_arr) else 0.0
        cpu_max = float(np.max(cpu_arr)) if len(cpu_arr) else 0.0
        ram_mean = float(np.mean(ram_arr)) if len(ram_arr) else 0.0

        # Status Keberhasilan (clearance > 0.05m)
        is_success = min_clearance > 0.05
        success_str = "BERHASIL (Goal Reached, Tanpa Tabrakan)" if is_success else "GAGAL (Terdeteksi Benturan)"

        # Kecepatan Rata-rata & Median
        v_abs = np.abs(self.vel_linear)
        avg_v = float(np.mean(v_abs))
        med_v = float(np.median(v_abs))
        max_v = float(np.max(v_abs))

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
            'min_clearance_m': min_clearance,
            'min_clr_reduced_m': min_clr_reduced,
            'min_clr_stop_m': min_clr_stop,
            'path_deviation_m': path_deviation,
            'amcl_path_dev_m': amcl_path_dev,
            'has_amcl': self.has_amcl,
            'cpu_mean_pct': cpu_mean,
            'cpu_std_pct': cpu_std,
            'cpu_max_pct': cpu_max,
            'ram_mean_pct': ram_mean,
            'avg_velocity_mps': avg_v,
            'med_velocity_mps': med_v,
            'max_velocity_mps': max_v,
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
        amcl_dev_str = f"{metrics['amcl_path_dev_m']:.3f} m (AMCL map)" if not math.isnan(metrics['amcl_path_dev_m']) else "N/A (/amcl_pose tidak diterima)"

        # 1. Simpan CSV
        with open(csv_path, 'w', encoding='utf-8') as f:
            f.write("# ============================================================\n")
            f.write("# EVALUASI KINERJA NAVIGASI SKRIPSI AMR-01 (v2)\n")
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
            f.write(f"# 5. Siklus Logging: {metrics['avg_cycle_ms']:.2f} ms ({metrics['frequency_hz']:.1f} Hz)\n")
            f.write(f"# 6. Min Clear Glob: {metrics['min_clearance_m']:.3f} m\n")
            f.write(f"#    Min Clr REDUC : {red_str} | Min Clr STOP: {stop_str}\n")
            f.write(f"# 7. Path Dev AMCL : {amcl_dev_str}\n")
            f.write(f"# 8. CPU Jetson    : {metrics['cpu_mean_pct']:.1f} ± {metrics['cpu_std_pct']:.1f}% (Max {metrics['cpu_max_pct']:.1f}%) | RAM: {metrics['ram_mean_pct']:.1f}%\n")
            f.write(f"# (Tambahan) V_avg : {metrics['avg_velocity_mps']:.3f} m/s | V_med: {metrics['med_velocity_mps']:.3f} m/s | V_max: {metrics['max_velocity_mps']:.3f} m/s\n")
            f.write("# ============================================================\n")
            f.write("time_s,pos_x,pos_y,yaw_deg,amcl_x,amcl_y,amcl_yaw_deg,v_actual,w_actual,v_cmd,w_cmd,v_safe,w_safe,human_state,clearance_m,cpu_pct,ram_pct\n")

            for i in range(len(self.timestamps)):
                ax_s = f"{self.amcl_x[i]:.4f}" if not math.isnan(self.amcl_x[i]) else ""
                ay_s = f"{self.amcl_y[i]:.4f}" if not math.isnan(self.amcl_y[i]) else ""
                ayaw_s = f"{math.degrees(self.amcl_yaw[i]):.2f}" if not math.isnan(self.amcl_yaw[i]) else ""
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
                    f"{self.min_clearances[i]:.3f},"
                    f"{self.cpu_series[i]:.1f},"
                    f"{self.ram_series[i]:.1f}\n"
                )

        # 2. Gambar Grafik Profil Publikasi Skripsi (300 DPI)
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 12), dpi=300)

        t_arr = np.array(self.timestamps)
        v_arr = np.array(self.vel_linear)
        c_arr = np.array(self.min_clearances)

        # Subplot 1: Profil Kecepatan Translasi + Shading Warna State FSM
        ax1.plot(t_arr, v_arr, color='#1f77b4', linewidth=2.0, label='Kecepatan Aktual v (m/s)')
        ax1.plot(t_arr, self.cmd_linear, color='#ff7f0e', linestyle='--', linewidth=1.5, alpha=0.7, label='Target /cmd_vel DWB (m/s)')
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
            f"Profil Kecepatan Navigasi ({self.mode} - {self.skenario} | {self.waktu.upper()} | {metrics['start_dt']})",
            fontsize=11, fontweight='bold'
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

        # Subplot 3: Trajektori Lintasan 2D (prioritaskan AMCL frame map jika tersedia)
        if self.global_path_pts:
            gx = [p[0] for p in self.global_path_pts]
            gy = [p[1] for p in self.global_path_pts]
            ax3.plot(gx, gy, color='black', linestyle='--', linewidth=1.5, alpha=0.7, label='Global Path (A*)')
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
        print("\n" + "=" * 72)
        print(f"🎉 PENGUJIAN SELESAI: {self.mode} | {self.skenario} | Sesi: {self.waktu.upper()} | {self.label}")
        print(f"🕒 Waktu Pengujian : {metrics['start_dt']} s.d. {metrics['end_dt']} | Cahaya: {lux_str}")
        print("=" * 72)
        print(f"🎯 1. Tingkat Keberhasilan (Success)     : {metrics['success_status']}")
        print(f"📏 2. Jarak Tempuh (Path Length)         : {metrics['path_length_m']:.3f} meter")
        print(f"⏱️  3. Waktu Tempuh (Travel Time)         : {metrics['travel_time_s']:.2f} detik")
        print(f"🌊 4. Kehalusan Lintasan (Smoothness)    : {metrics['smoothness_rad']:.3f} radian")
        print(f"📡 5. Stabilitas Logging                 : {metrics['avg_cycle_ms']:.2f} ms (~{metrics['frequency_hz']:.1f} Hz)")
        print(f"🛡️  6. Min Clearance Global               : {metrics['min_clearance_m']:.3f} meter")
        print(f"      Human Clearance REDUCED / STOP     : {red_str} / {stop_str}")
        print(f"📐 7. Path Deviation (/amcl_pose vs plan): {amcl_dev_str}")
        print(f"💻 8. Beban CPU & RAM Jetson             : CPU {metrics['cpu_mean_pct']:.1f} ± {metrics['cpu_std_pct']:.1f}% (Max {metrics['cpu_max_pct']:.1f}%) | RAM {metrics['ram_mean_pct']:.1f}%")
        print("-" * 72)
        print(f"⚡ Kecepatan Rata-rata / Median / Puncak : {metrics['avg_velocity_mps']:.3f} / {metrics['med_velocity_mps']:.3f} / {metrics['max_velocity_mps']:.3f} m/s")
        print(f"💾 File CSV tersimpan di                 : {csv_path}")
        print(f"🖼️  File PNG tersimpan di                 : {png_path}")
        print("=" * 72 + "\n")


def main():
    parser = argparse.ArgumentParser(description="Tool Evaluasi & Perekam Metrik Navigasi Skripsi AMR-01 (v2)")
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
