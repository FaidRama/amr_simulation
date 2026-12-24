#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=============================================================================
 SUITE PENGUJIAN HUMAN-AWARE BEHAVIOR AMR — VERSI REVISI (5 TRIAL / SKENARIO)
=============================================================================
 Fokus 100% pada subsistem Human-Aware Behavior (tanpa komparasi Nav2/DWA):
   [1] Uji 1 : Deteksi Manusia & Performa Komputasi Edge AI (YOLO11n-Pose)
   [2] Uji 2 : Akurasi Estimasi Jarak Monokular & Klasifikasi Zona Kedekatan
   [3] Uji 3 : Selektivitas Filter Koridor Tengah (In vs Outside Corridor)
   [4] Uji 4 : Klasifikasi Aktivitas, Arah, Ego-Motion (/odom) & Multi-Person
   [5] Uji 5 : Stabilitas FSM (Hysteresis & Asymmetric Debounce / Chattering)
   [6] Uji 6 : Respons Pembatasan Kecepatan (/cmd_vel_safe) & Siklus FSM 4-Fase
   [7] Cek Progres Pengumpulan Data (Target 5/5 Trial per Skenario)
   [8] Diagnostik Live Status Topik ROS 2 Pra-Uji

 Fitur Anti-File-Sampah:
   - Data direkam ke memori dulu (BELUM menulis file CSV ke disk).
   - Setiap selesai 1 trial, sistem menampilkan ringkasan dan SELALU bertanya:
     [y] Simpan CSV / [n] Buang & ULANG trial ini / [q] Buang & kembali ke menu.
   - Tekan Ctrl+C kapan saja saat merekam jika trial dirasa gagal -> langsung
     berhenti dan ditanya simpan atau buang (tidak keluar dari program).

 Direktori output default TERPISAH dari uji lama:
   <workspace_root>/hasil_pengujian_human_aware_v2/
=============================================================================
"""

import argparse
import csv
import glob
import json
import math
import os
import re
import statistics
import sys
import threading
import time
from collections import Counter
from datetime import datetime

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False


ROBOT_RADIUS_M = 0.29  # Radius footprint sasis robot (m)
DEFAULT_TRIALS = 5
OUTPUT_FOLDER_NAME = "hasil_pengujian_human_aware_v2"


def resolve_output_dir(custom_dir: str = None) -> str:
    """Simpan hasil ke <workspace_root>/hasil_pengujian_human_aware_v2 (terpisah dari uji lama)."""
    if custom_dir:
        return os.path.abspath(os.path.expanduser(custom_dir))
    for base in (os.path.dirname(os.path.abspath(__file__)), os.getcwd()):
        cur = os.path.abspath(base)
        while True:
            if os.path.isdir(os.path.join(cur, ".git")) or (
                os.path.basename(cur) != "src"
                and os.path.isdir(os.path.join(cur, "src", "amr_simulation"))
                and os.path.isdir(os.path.join(cur, "src", "amr_dashboard"))
            ):
                return os.path.join(cur, OUTPUT_FOLDER_NAME)
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    return os.path.expanduser(f"~/{OUTPUT_FOLDER_NAME}")


def sanitize_slug(text: str, default: str = "uji") -> str:
    cleaned = "".join(ch if (ch.isalnum() or ch in ("-", "_", ".")) else "_" for ch in text.strip().lower())
    cleaned = cleaned.strip("_.")
    return cleaned if cleaned else default


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def mean_sd(values):
    if not values:
        return 0.0, 0.0
    avg = statistics.mean(values)
    sd = statistics.stdev(values) if len(values) > 1 else 0.0
    return avg, sd


def count_state_transitions(seq) -> int:
    if len(seq) < 2:
        return 0
    return sum(1 for i in range(1, len(seq)) if seq[i] != seq[i - 1])


def raw_state_without_hysteresis(ratio, t_med: float = 0.60, t_near: float = 0.85, in_corridor: bool = True) -> str:
    """State pembanding murni tanpa hysteresis maupun debounce pada rasio bbox."""
    if not in_corridor or ratio is None:
        return "NORMAL"
    if ratio >= t_near:
        return "SAFE_STOP"
    if ratio >= t_med:
        return "REDUCED_SPEED"
    return "NORMAL"


def expected_zone_from_distance(d_m: float) -> str:
    if d_m <= 1.87:
        return "NEAR"
    if d_m <= 2.65:
        return "MEDIUM"
    return "FAR"


def countdown(sec: int = 3, label: str = ""):
    if label:
        print(f"\n⏳ Bersiap: {label}")
    for i in range(sec, 0, -1):
        print(f"   Mulai dalam {i}...")
        time.sleep(1.0)


def input_float(prompt: str, default: float) -> float:
    raw = input(f"{prompt} (default {default}): ").strip().replace(",", ".")
    if not raw:
        return default
    try:
        return float(raw)
    except ValueError:
        print(f"   ⚠️ Input tidak valid, memakai default {default}")
        return default


def input_int(prompt: str, default: int) -> int:
    raw = input(f"{prompt} (default {default}): ").strip()
    if not raw:
        return default
    try:
        val = int(raw)
        return val if val > 0 else default
    except ValueError:
        print(f"   ⚠️ Input tidak valid, memakai default {default}")
        return default


def count_existing_trials(sub_dir: str, prefix: str) -> int:
    if not os.path.isdir(sub_dir):
        return 0
    pattern = os.path.join(sub_dir, f"{prefix}_t*.csv")
    return len(glob.glob(pattern))


def next_trial_number(sub_dir: str, prefix: str) -> int:
    """Tentukan nomor trial berikutnya secara otomatis berdasarkan file eksisting."""
    if not os.path.isdir(sub_dir):
        return 1
    existing = glob.glob(os.path.join(sub_dir, f"{prefix}_t*.csv"))
    max_n = 0
    for fp in existing:
        m = re.search(r"_t(\d+)_", os.path.basename(fp))
        if m:
            max_n = max(max_n, int(m.group(1)))
    return max_n + 1


def prompt_save_or_retry(csv_path: str, header, rows, reasons=None) -> str:
    """
    Selalu tanyakan dulu sebelum menyimpan file CSV ke disk.
    Return: 'save', 'retry', atau 'quit'.
    """
    has_warn = bool(reasons)
    if has_warn:
        print("\n" + "!" * 72)
        print(" ⚠️ PERINGATAN KUALITAS DATA TRIAL (POTENSI TIDAK VALID):")
        for r in reasons:
            print(f"    - {r}")
        print("!" * 72)

    default_choice = "n" if has_warn else "y"
    while True:
        ans = input(
            f"\n💾 Simpan trial ini ke '{os.path.basename(csv_path)}'?\n"
            f"   [y] Simpan CSV  |  [n] Buang & ULANG trial ini  |  [q] Buang & keluar ke menu "
            f"(default {default_choice}): "
        ).strip().lower()
        if not ans:
            ans = default_choice
        if ans == "y":
            if not rows:
                print("   ❌ Tidak ada baris data untuk disimpan. Pilih 'n' untuk ulang atau 'q' untuk keluar.")
                continue
            with open(csv_path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(header)
                writer.writerows(rows)
            print(f"   ✅ TERSIMPAN ({len(rows)} baris): {csv_path}")
            return "save"
        if ans == "n":
            print("   🗑️ Data trial dibuang (TIDAK disimpan). Mengulang nomor trial yang sama...")
            return "retry"
        if ans == "q":
            print("   🗑️ Data trial dibuang (TIDAK disimpan). Kembali ke menu utama.")
            return "quit"
        print("   ⚠️ Ketik 'y', 'n', atau 'q'.")


def wait_next_trial(cur_idx: int, total_runs: int) -> bool:
    if cur_idx >= total_runs:
        return False
    ans = input(
        f"\n➡️ Tekan ENTER untuk lanjut ke pengulangan {cur_idx + 1}/{total_runs} (atau ketik 'q' untuk berhenti): "
    ).strip().lower()
    return ans != "q"


if HAS_ROS2:
    class BehaviorTestNode(Node):
        def __init__(self):
            super().__init__("behavior_test_node_v2")

            self.lock = threading.Lock()
            self.human_info = {}
            self.human_state = "UNKNOWN"
            self.human_status = "UNKNOWN"
            self.human_nav_mode = "UNKNOWN"
            self.cmd_vel_in = 0.0
            self.cmd_vel_w_in = 0.0
            self.cmd_vel_safe = 0.0
            self.cmd_vel_w_safe = 0.0
            self.odom_v = 0.0
            self.odom_w = 0.0
            self.odom_x = 0.0
            self.odom_y = 0.0
            self.odom_yaw = 0.0
            self.min_scan_range = None
            self.voice_status = {}

            self.ts = {
                "info": 0.0,
                "state": 0.0,
                "status": 0.0,
                "nav_mode": 0.0,
                "cmd_in": 0.0,
                "cmd_safe": 0.0,
                "odom": 0.0,
                "scan": 0.0,
                "voice": 0.0,
            }

            sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

            self.create_subscription(String, "/human_info", self.on_human_info, 10)
            self.create_subscription(String, "/human_state", self.on_human_state, 10)
            self.create_subscription(String, "/human_status", self.on_human_status, 10)
            self.create_subscription(String, "/human_nav_mode", self.on_human_nav_mode, 10)
            self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
            self.create_subscription(Twist, "/cmd_vel_safe", self.on_cmd_vel_safe, 10)
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)
            self.create_subscription(LaserScan, "/scan_filtered", self.on_scan, sensor_qos)
            self.create_subscription(String, "/robot_voice/status", self.on_voice_status, 10)

        def on_human_info(self, msg: String):
            try:
                data = json.loads(msg.data)
                with self.lock:
                    self.human_info = data
                    self.ts["info"] = time.time()
            except Exception:
                pass

        def on_human_state(self, msg: String):
            with self.lock:
                self.human_state = msg.data.strip().upper()
                self.ts["state"] = time.time()

        def on_human_status(self, msg: String):
            with self.lock:
                self.human_status = msg.data.strip().upper()
                self.ts["status"] = time.time()

        def on_human_nav_mode(self, msg: String):
            with self.lock:
                self.human_nav_mode = msg.data.strip().upper()
                self.ts["nav_mode"] = time.time()

        def on_cmd_vel(self, msg: Twist):
            with self.lock:
                self.cmd_vel_in = float(msg.linear.x)
                self.cmd_vel_w_in = float(msg.angular.z)
                self.ts["cmd_in"] = time.time()

        def on_cmd_vel_safe(self, msg: Twist):
            with self.lock:
                self.cmd_vel_safe = float(msg.linear.x)
                self.cmd_vel_w_safe = float(msg.angular.z)
                self.ts["cmd_safe"] = time.time()

        def on_odom(self, msg: Odometry):
            pos = msg.pose.pose.position
            ori = msg.pose.pose.orientation
            yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
            with self.lock:
                self.odom_v = float(msg.twist.twist.linear.x)
                self.odom_w = float(msg.twist.twist.angular.z)
                self.odom_x = float(pos.x)
                self.odom_y = float(pos.y)
                self.odom_yaw = yaw
                self.ts["odom"] = time.time()

        def on_scan(self, msg: LaserScan):
            valid = [r for r in msg.ranges if math.isfinite(r) and r > 0.05]
            min_r = min(valid) if valid else None
            with self.lock:
                self.min_scan_range = min_r
                self.ts["scan"] = time.time()

        def on_voice_status(self, msg: String):
            try:
                data = json.loads(msg.data)
                with self.lock:
                    self.voice_status = data
                    self.ts["voice"] = time.time()
            except Exception:
                pass

        def get_snapshot(self):
            now = time.time()
            with self.lock:
                ages = {k: (now - t if t > 0.0 else 999.0) for k, t in self.ts.items()}
                min_r = self.min_scan_range
                clearance = max(0.0, min_r - ROBOT_RADIUS_M) if min_r is not None else None
                return {
                    "t": now,
                    "info": dict(self.human_info),
                    "state": self.human_state,
                    "status": self.human_status,
                    "nav_mode": self.human_nav_mode,
                    "cmd_in": self.cmd_vel_in,
                    "cmd_w_in": self.cmd_vel_w_in,
                    "cmd_safe": self.cmd_vel_safe,
                    "cmd_w_safe": self.cmd_vel_w_safe,
                    "odom_v": self.odom_v,
                    "odom_w": self.odom_w,
                    "odom_x": self.odom_x,
                    "odom_y": self.odom_y,
                    "odom_yaw": self.odom_yaw,
                    "min_scan_m": min_r,
                    "clearance_m": clearance,
                    "voice": dict(self.voice_status),
                    "ages": ages,
                    "info_age": ages["info"],
                }


# =============================================================================
# UJI 1: DETEKSI MANUSIA & PERFORMA KOMPUTASI EDGE AI (YOLO11n-Pose)
# =============================================================================
def run_test_1_edge_ai(node, out_dir: str):
    sub_dir = os.path.join(out_dir, "uji1_edge_ai")
    os.makedirs(sub_dir, exist_ok=True)

    modes = {
        "1": ("terang", "Pencahayaan Terang Standar (Subjek Berdiri, 10 dtk / 100 frame)"),
        "2": ("beban_terpadu", "Beban Komputasi Terpadu (Deteksi + Tracking + Aktivitas + FSM)"),
        "3": ("redup", "Pencahayaan Redup / Low-Light (Opsional Pengecekan Batas)"),
    }

    print("\n" + "=" * 72)
    print(" ⚡ UJI 1: DETEKSI MANUSIA & PERFORMA KOMPUTASI EDGE AI (TARGET 5 TRIAL)")
    for k, (slug, desc) in modes.items():
        n_done = count_existing_trials(sub_dir, f"uji1_edge_{slug}")
        print(f"  [{k}] {slug:14s} [{n_done}/{DEFAULT_TRIALS}] — {desc}")
    print("=" * 72)

    ch = input("Pilih kondisi uji (1-3, default 1): ").strip() or "1"
    if ch not in modes:
        print("❌ Pilihan tidak valid.")
        return

    cond, desc = modes[ch]
    lux_str = input("Intensitas cahaya Lux (opsional, ENTER untuk skip): ").strip()
    gt_act = input("Aktivitas subjek [STANDING/SITTING/WALKING] (default STANDING): ").strip().upper() or "STANDING"
    duration = input_float("Durasi per trial (detik)", 10.0)
    prefix = f"uji1_edge_{cond}"
    existing_cnt = count_existing_trials(sub_dir, prefix)
    rem = max(1, DEFAULT_TRIALS - existing_cnt)
    n_runs = input_int(f"Jumlah trial yang akan direkam sekarang (sudah ada {existing_cnt}/{DEFAULT_TRIALS})", rem)

    header = [
        "timestamp", "elapsed_s", "trial_no", "lighting_cond", "lux", "gt_activity",
        "human_detected", "confidence", "pred_activity", "distance_m",
        "infer_ms", "fps"
    ]

    batch_stats = []
    done_in_session = 0
    while done_in_session < n_runs:
        trial_no = next_trial_number(sub_dir, prefix)
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(sub_dir, f"{prefix}_t{trial_no}_{ts_str}.csv")

        countdown(3, f"Uji 1 [{cond}] — Trial #{trial_no} ({done_in_session + 1}/{n_runs})")
        print(f"🔴 MEREKAM SELAMA {duration:.1f} DETIK (10 Hz)... (Ctrl+C jika ingin batal/stop awal)\n")

        rows, infers, fps_list, confs = [], [], [], []
        detected_cnt, act_ok_cnt, total_cnt = 0, 0, 0
        t_start = time.time()

        try:
            while (time.time() - t_start) < duration:
                snap = node.get_snapshot()
                info = snap["info"]
                elapsed = time.time() - t_start
                if snap["info_age"] < 1.0 and info:
                    total_cnt += 1
                    det = int(info.get("persons", 0)) > 0
                    conf = info.get("confidence")
                    act = info.get("activity", "NONE")
                    dist = info.get("distance_m", "")
                    inf_ms = float(info.get("infer_ms", 0.0) or 0.0)
                    fps_v = float(info.get("fps", 0.0) or 0.0)

                    if det:
                        detected_cnt += 1
                    if conf is not None:
                        confs.append(float(conf))
                    if act == gt_act:
                        act_ok_cnt += 1
                    infers.append(inf_ms)
                    fps_list.append(fps_v)

                    rows.append([
                        round(snap["t"], 3), round(elapsed, 3), trial_no, cond, lux_str, gt_act,
                        det, conf if conf is not None else "", act, dist, inf_ms, fps_v
                    ])
                    print(
                        f"[T{trial_no} | {elapsed:4.1f}s] Det={str(det):5s} | Conf={str(conf):>5s} "
                        f"| Act={act:8s} | Infer={inf_ms:4.0f}ms | FPS={fps_v:4.1f}"
                    )
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n⏹️ Perekaman dihentikan lebih awal oleh pengguna.")

        inf_avg, inf_sd = mean_sd(infers)
        fps_avg, fps_sd = mean_sd(fps_list)
        conf_avg, _ = mean_sd(confs)
        det_rate = (detected_cnt / max(total_cnt, 1)) * 100.0
        act_acc = (act_ok_cnt / max(total_cnt, 1)) * 100.0

        print("\n" + "-" * 72)
        print(f" 📊 PRATINJAU TRIAL #{trial_no} ({total_cnt} frame)")
        print(f"    Detection Rate : {det_rate:.1f}% | Confidence : {conf_avg:.3f} | Akurasi {gt_act}: {act_acc:.1f}%")
        print(f"    Inferensi      : {inf_avg:.2f} ± {inf_sd:.2f} ms | Throughput : {fps_avg:.2f} ± {fps_sd:.2f} FPS")
        print("-" * 72)

        reasons = []
        if total_cnt < 20:
            reasons.append(f"Sampel terlalu sedikit ({total_cnt} frame) — cek /human_info.")
        if cond != "redup" and detected_cnt == 0:
            reasons.append("Tidak ada manusia terdeteksi (persons = 0 sepanjang rekaman).")

        decision = prompt_save_or_retry(csv_path, header, rows, reasons)
        if decision == "retry":
            continue
        if decision == "quit":
            break

        batch_stats.append((trial_no, total_cnt, det_rate, conf_avg, inf_avg, fps_avg))
        done_in_session += 1
        if not wait_next_trial(done_in_session, n_runs):
            break

    if batch_stats:
        print("\n" + "=" * 72)
        print(f" 📋 REKAP SESI UJI 1 [{cond}] ({len(batch_stats)} Trial Tersimpan):")
        for r in batch_stats:
            print(f"    Trial #{r[0]}: N={r[1]:3d} | Det={r[2]:5.1f}% | Conf={r[3]:.3f} | Infer={r[4]:5.2f} ms | FPS={r[5]:5.2f}")
        print(f" ➡️ Rata-rata: Det={statistics.mean(r[2] for r in batch_stats):.1f}% | "
              f"Conf={statistics.mean(r[3] for r in batch_stats):.3f} | "
              f"Infer={statistics.mean(r[4] for r in batch_stats):.2f} ms | "
              f"FPS={statistics.mean(r[5] for r in batch_stats):.2f}")
        print("=" * 72)


# =============================================================================
# UJI 2: AKURASI ESTIMASI JARAK MONOKULAR & KLASIFIKASI ZONA KEDEKATAN
# =============================================================================
def run_test_2_distance_accuracy(node, out_dir: str):
    sub_dir = os.path.join(out_dir, "uji2_jarak")
    os.makedirs(sub_dir, exist_ok=True)

    dist_presets = [1.50, 2.00, 2.50, 3.00, 3.50]

    print("\n" + "=" * 72)
    print(" 📏 UJI 2: AKURASI ESTIMASI JARAK MONOKULAR & ZONA (TARGET 5 TRIAL/TITIK)")
    for i, d_val in enumerate(dist_presets, 1):
        prefix = f"uji2_jarak_{d_val:.2f}m"
        n_done = count_existing_trials(sub_dir, prefix)
        print(f"  [{i}] Jarak {d_val:.2f} m (Zona {expected_zone_from_distance(d_val):6s}) — [{n_done}/{DEFAULT_TRIALS}]")
    print("  [6] Titik jarak kustom (input manual)")
    print("=" * 72)

    ch = input("Pilih titik jarak (1-6): ").strip()
    if ch in ("1", "2", "3", "4", "5"):
        d_true = dist_presets[int(ch) - 1]
    elif ch == "6":
        d_true = input_float("Masukkan jarak ground truth meteran (m)", 2.0)
    else:
        print("❌ Pilihan tidak valid.")
        return

    subject = sanitize_slug(input("Label subjek (default rifdah_160cm): ").strip() or "rifdah_160cm")
    height_cm = input_float("Tinggi badan subjek (cm)", 160.0)
    def_zone = expected_zone_from_distance(d_true)
    exp_zone = input(f"Zona seharusnya [NEAR/MEDIUM/FAR] (default {def_zone}): ").strip().upper() or def_zone
    duration = input_float("Durasi perekaman per trial (detik)", 5.0)

    prefix = f"uji2_jarak_{d_true:.2f}m"
    existing_cnt = count_existing_trials(sub_dir, prefix)
    rem = max(1, DEFAULT_TRIALS - existing_cnt)
    n_runs = input_int(f"Jumlah trial direkam sekarang (sudah ada {existing_cnt}/{DEFAULT_TRIALS})", rem)

    header = [
        "timestamp", "elapsed_s", "trial_no", "subject", "height_cm",
        "true_distance_m", "ratio_h", "ratio_active", "est_distance_m",
        "abs_error_m", "rel_error_pct", "expected_zone", "pred_zone",
        "in_corridor", "confidence"
    ]

    batch_stats = []
    done_in_session = 0
    while done_in_session < n_runs:
        trial_no = next_trial_number(sub_dir, prefix)
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(sub_dir, f"{prefix}_t{trial_no}_{subject}_{ts_str}.csv")

        countdown(3, f"Subjek {subject} di jarak {d_true:.2f} m — Trial #{trial_no} ({done_in_session + 1}/{n_runs})")
        print(f"🔴 MEREKAM SELAMA {duration:.1f} DETIK (10 Hz)... (Ctrl+C jika ingin batal/stop awal)\n")

        rows, dists, ratios_h, abs_errs, rel_errs, zone_preds = [], [], [], [], [], []
        t_start = time.time()

        try:
            while (time.time() - t_start) < duration:
                snap = node.get_snapshot()
                info = snap["info"]
                elapsed = time.time() - t_start
                if snap["info_age"] < 1.0 and info and info.get("distance_m") is not None:
                    d_est = float(info["distance_m"])
                    r_h = info.get("ratio_h")
                    r_act = info.get("ratio")
                    z_pred = info.get("zone", "NONE")
                    in_corr = bool(info.get("target_in_corridor", False))
                    conf = info.get("confidence", 0.0)

                    err_abs = abs(d_est - d_true)
                    err_rel = (err_abs / max(d_true, 1e-6)) * 100.0

                    rows.append([
                        round(snap["t"], 3), round(elapsed, 3), trial_no, subject, height_cm,
                        round(d_true, 3), r_h, r_act, round(d_est, 3),
                        round(err_abs, 4), round(err_rel, 2), exp_zone, z_pred,
                        in_corr, conf
                    ])
                    dists.append(d_est)
                    if r_h is not None:
                        ratios_h.append(float(r_h))
                    abs_errs.append(err_abs)
                    rel_errs.append(err_rel)
                    zone_preds.append(z_pred)

                    print(
                        f"[T{trial_no} | {elapsed:4.1f}s] d_true={d_true:.2f}m | d_est={d_est:.2f}m "
                        f"| err={err_abs*100:4.1f}cm ({err_rel:4.1f}%) | h/H={r_h} | Zona={z_pred}"
                    )
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n⏹️ Perekaman dihentikan lebih awal oleh pengguna.")

        d_mean, d_sd = mean_sd(dists)
        rh_mean, _ = mean_sd(ratios_h)
        mae = statistics.mean(abs_errs) if abs_errs else 0.0
        rmse = math.sqrt(sum(e * e for e in abs_errs) / len(abs_errs)) if abs_errs else 0.0
        mape = statistics.mean(rel_errs) if rel_errs else 0.0
        zone_acc = (sum(1 for z in zone_preds if z == exp_zone) / len(zone_preds)) * 100.0 if zone_preds else 0.0

        print("\n" + "-" * 72)
        print(f" 📊 PRATINJAU TRIAL #{trial_no} ({d_true:.2f} m, N={len(dists)})")
        print(f"    d_est={d_mean:.3f} ± {d_sd:.3f} m | h/H={rh_mean:.3f} | MAE={mae:.3f} m | MAPE={mape:.2f}% | Zona={zone_acc:.1f}%")
        print("-" * 72)

        reasons = []
        if len(dists) < 15:
            reasons.append(f"Sampel jarak valid terlalu sedikit ({len(dists)} frame). Pastikan subjek berada di tengah koridor.")

        decision = prompt_save_or_retry(csv_path, header, rows, reasons)
        if decision == "retry":
            continue
        if decision == "quit":
            break

        batch_stats.append((trial_no, len(dists), d_mean, mae, rmse, mape, zone_acc))
        done_in_session += 1
        if not wait_next_trial(done_in_session, n_runs):
            break

    if batch_stats:
        print("\n" + "=" * 72)
        print(f" 📋 REKAP SESI UJI 2 — JARAK {d_true:.2f} m ({len(batch_stats)} Trial Tersimpan):")
        for r in batch_stats:
            print(f"    Trial #{r[0]}: N={r[1]:2d} | d_est={r[2]:.3f}m | MAE={r[3]:.3f}m | RMSE={r[4]:.3f}m | MAPE={r[5]:5.2f}% | Zona={r[6]:5.1f}%")
        print(f" ➡️ Gabungan: MAE={statistics.mean(r[3] for r in batch_stats):.3f} m | "
              f"MAPE={statistics.mean(r[5] for r in batch_stats):.2f}% | "
              f"Zona={statistics.mean(r[6] for r in batch_stats):.1f}%")
        print("=" * 72)


# =============================================================================
# UJI 3: SELEKTIVITAS FILTER KORIDOR TENGAH (IN VS OUTSIDE CORRIDOR)
# =============================================================================
def run_test_3_corridor_selectivity(node, out_dir: str):
    sub_dir = os.path.join(out_dir, "uji3_koridor")
    os.makedirs(sub_dir, exist_ok=True)

    presets = {
        "1": ("dalam_near", True, "SAFE_STOP", "Dalam Koridor Tengah (NEAR ~1.5m)"),
        "2": ("dalam_medium", True, "REDUCED_SPEED", "Dalam Koridor Tengah (MEDIUM ~2.2m)"),
        "3": ("luar_kiri", False, "NORMAL", "Di Luar Koridor Kiri (~2.2m)"),
        "4": ("luar_kanan", False, "NORMAL", "Di Luar Koridor Kanan (~2.2m)"),
        "5": ("luar_samping_near", False, "NORMAL", "Di Luar Koridor Samping Dekat (~1.5m, opsional)"),
    }

    print("\n" + "=" * 72)
    print(" 🎯 UJI 3: SELEKTIVITAS FILTER KORIDOR TENGAH (TARGET 5 TRIAL/POSISI)")
    for k, (slug, exp_in, exp_st, desc) in presets.items():
        n_done = count_existing_trials(sub_dir, f"uji3_koridor_{slug}")
        print(f"  [{k}] {slug:18s} [{n_done}/{DEFAULT_TRIALS}] — {desc} -> FSM={exp_st}")
    print("=" * 72)

    ch = input("Pilih skenario (1-5): ").strip()
    if ch not in presets:
        print("❌ Pilihan tidak valid.")
        return

    label, exp_in_corr, exp_state, desc = presets[ch]
    duration = input_float("Durasi per trial (detik)", 5.0)
    prefix = f"uji3_koridor_{label}"
    existing_cnt = count_existing_trials(sub_dir, prefix)
    rem = max(1, DEFAULT_TRIALS - existing_cnt)
    n_runs = input_int(f"Jumlah trial direkam sekarang (sudah ada {existing_cnt}/{DEFAULT_TRIALS})", rem)

    header = [
        "timestamp", "elapsed_s", "trial_no", "scenario", "expected_in_corridor",
        "expected_state", "persons_total", "corridor_persons",
        "target_in_corridor", "distance_m", "fsm_state", "human_status"
    ]

    batch_stats = []
    done_in_session = 0
    while done_in_session < n_runs:
        trial_no = next_trial_number(sub_dir, prefix)
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(sub_dir, f"{prefix}_t{trial_no}_{ts_str}.csv")

        countdown(3, f"{desc} — Trial #{trial_no} ({done_in_session + 1}/{n_runs})")
        print(f"🔴 MEREKAM SELAMA {duration:.1f} DETIK (10 Hz)... (Ctrl+C jika ingin batal/stop awal)\n")

        rows, records = [], []
        t_start = time.time()

        try:
            while (time.time() - t_start) < duration:
                snap = node.get_snapshot()
                info = snap["info"]
                elapsed = time.time() - t_start
                if snap["info_age"] < 1.0 and info:
                    n_p = int(info.get("persons", 0))
                    n_c = int(info.get("corridor_persons", 0))
                    in_c = bool(info.get("target_in_corridor", False))
                    dist = info.get("distance_m", "")
                    st = snap["state"]
                    h_status = snap["status"]

                    rows.append([
                        round(snap["t"], 3), round(elapsed, 3), trial_no, label, exp_in_corr,
                        exp_state, n_p, n_c, in_c, dist, st, h_status
                    ])
                    records.append((in_c, st, n_p))
                    print(
                        f"[T{trial_no} | {elapsed:4.1f}s] Persons={n_p} | InCorr={str(in_c):5s} ({n_c}) "
                        f"| Dist={str(dist):>5s}m | FSM={st}"
                    )
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n⏹️ Perekaman dihentikan lebih awal oleh pengguna.")

        n_tot = len(records)
        corr_ok_pct = (sum(1 for r in records if r[0] == exp_in_corr) / n_tot) * 100.0 if n_tot else 0.0
        state_ok_pct = (sum(1 for r in records if r[1] == exp_state) / n_tot) * 100.0 if n_tot else 0.0

        print("\n" + "-" * 72)
        print(f" 📊 PRATINJAU TRIAL #{trial_no} ({label}, N={n_tot})")
        print(f"    Akurasi Koridor : {corr_ok_pct:.1f}% | Kecocokan FSM ({exp_state}): {state_ok_pct:.1f}%")
        print("-" * 72)

        reasons = []
        if n_tot < 15:
            reasons.append(f"Sampel terlalu sedikit ({n_tot} frame).")
        if records and max(r[2] for r in records) == 0:
            reasons.append("Manusia tidak terlihat kamera sama sekali (persons = 0).")

        decision = prompt_save_or_retry(csv_path, header, rows, reasons)
        if decision == "retry":
            continue
        if decision == "quit":
            break

        batch_stats.append((trial_no, n_tot, corr_ok_pct, state_ok_pct))
        done_in_session += 1
        if not wait_next_trial(done_in_session, n_runs):
            break

    if batch_stats:
        print("\n" + "=" * 72)
        print(f" 📋 REKAP SESI UJI 3 [{label}] ({len(batch_stats)} Trial Tersimpan):")
        for r in batch_stats:
            print(f"    Trial #{r[0]}: N={r[1]:2d} | Akurasi Koridor={r[2]:5.1f}% | FSM OK={r[3]:5.1f}%")
        print(f" ➡️ Rata-rata: Koridor={statistics.mean(r[2] for r in batch_stats):.1f}% | FSM={statistics.mean(r[3] for r in batch_stats):.1f}%")
        print("=" * 72)


# =============================================================================
# UJI 4: AKURASI KLASIFIKASI AKTIVITAS, ARAH, EGO-MOTION & MULTI-PERSON
# =============================================================================
def run_test_4_activity_accuracy(node, out_dir: str):
    sub_dir = os.path.join(out_dir, "uji4_aktivitas")
    os.makedirs(sub_dir, exist_ok=True)

    scenarios = {
        "1": ("static_standing", "STANDING", "STATIONARY", "static", "Berdiri diam di depan kamera (robot diam)"),
        "2": ("static_walking_opp", "WALKING", "OPPOSITE_DIRECTION", "static", "Berjalan mendekati / berlawanan arah robot"),
        "3": ("static_walking_same", "WALKING", "SAME_DIRECTION", "static", "Berjalan menjauh / searah robot"),
        "4": ("static_sitting", "SITTING", "STATIONARY", "static", "Duduk di kursi di depan kamera (robot diam)"),
        "5": ("ego_standing", "STANDING", "STATIONARY", "ego_motion", "EGO-MOTION: Berdiri diam saat robot melaju maju"),
        "6": ("ego_sitting", "SITTING", "STATIONARY", "ego_motion", "EGO-MOTION: Duduk di kursi saat robot melaju maju"),
        "7": ("multi_person", "STANDING", "ANY", "multi_person", "MULTI-PERSON (2 orang): 1 duduk + 1 berdiri/berjalan di koridor"),
    }

    print("\n" + "=" * 72)
    print(" 🧍 UJI 4: KLASIFIKASI AKTIVITAS, ARAH, EGO-MOTION & MULTI-PERSON (5 TRIAL)")
    for k, (slug, act, dr, tag, desc) in scenarios.items():
        n_done = count_existing_trials(sub_dir, f"uji4_act_{slug}")
        print(f"  [{k}] {slug:20s} [{n_done}/{DEFAULT_TRIALS}] — {desc}")
    print("=" * 72)

    choice = input("Pilih skenario (1-7): ").strip()
    if choice not in scenarios:
        print("❌ Pilihan tidak valid.")
        return

    slug, gt_activity, gt_dir, tag, desc = scenarios[choice]
    exp_fsm_multi = None
    if tag == "multi_person":
        gt_activity = input("Aktivitas target kritis [STANDING/WALKING/SITTING] (default STANDING): ").strip().upper() or "STANDING"
        exp_fsm_multi = input("State FSM diharapkan [NORMAL/REDUCED_SPEED/SAFE_STOP] (default SAFE_STOP): ").strip().upper() or "SAFE_STOP"

    duration = input_float("Durasi per trial (detik)", 5.0)
    steady_start_s = input_float("Mulai hitung fase steady-state dari detik ke-", 1.0)
    prefix = f"uji4_act_{slug}"
    existing_cnt = count_existing_trials(sub_dir, prefix)
    rem = max(1, DEFAULT_TRIALS - existing_cnt)
    n_runs = input_int(f"Jumlah trial direkam sekarang (sudah ada {existing_cnt}/{DEFAULT_TRIALS})", rem)

    header = [
        "timestamp", "elapsed_s", "trial_no", "mode_tag", "gt_activity", "gt_direction",
        "pred_activity", "pred_direction", "speed_m_s", "robot_v_odom",
        "distance_m", "in_corridor", "n_persons", "corridor_persons",
        "fsm_state", "infer_ms", "fps"
    ]

    batch_stats = []
    done_in_session = 0
    while done_in_session < n_runs:
        trial_no = next_trial_number(sub_dir, prefix)
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(sub_dir, f"{prefix}_t{trial_no}_{ts_str}.csv")

        countdown(3, f"{desc} — Trial #{trial_no} ({done_in_session + 1}/{n_runs})")
        print(f"🔴 MEREKAM SELAMA {duration:.1f} DETIK (10 Hz)... (Ctrl+C jika ingin batal/stop awal)\n")

        rows, records = [], []
        t_start = time.time()

        try:
            while (time.time() - t_start) < duration:
                snap = node.get_snapshot()
                info = snap["info"]
                if snap["info_age"] < 1.0 and info:
                    p_act = info.get("activity", "NONE")
                    p_dir = info.get("direction", "UNKNOWN")
                    p_spd = float(info.get("speed_m_s", 0.0) or 0.0)
                    rob_v = float(info.get("robot_v_odom", snap["odom_v"]) or 0.0)
                    dist = info.get("distance_m", "")
                    in_corr = bool(info.get("target_in_corridor", False))
                    n_p = int(info.get("persons", 0))
                    n_c = int(info.get("corridor_persons", 0))
                    state = snap["state"]
                    infer = float(info.get("infer_ms", 0) or 0)
                    fps = float(info.get("fps", 0) or 0)
                    elapsed = time.time() - t_start

                    rows.append([
                        round(snap["t"], 3), round(elapsed, 3), trial_no, tag, gt_activity, gt_dir,
                        p_act, p_dir, p_spd, round(rob_v, 3), dist, in_corr, n_p, n_c,
                        state, infer, fps
                    ])
                    records.append({
                        "elapsed": elapsed, "act": p_act, "dir": p_dir,
                        "spd": p_spd, "rob_v": rob_v, "state": state, "n_p": n_p
                    })
                    print(
                        f"[T{trial_no} | {elapsed:4.1f}s] Pred: {p_act:8s} ({p_dir:18s}) | v_h={p_spd:.2f} "
                        f"v_rob={rob_v:.2f} | d={str(dist):>5s}m | N={n_p} | FSM={state}"
                    )
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n⏹️ Perekaman dihentikan lebih awal oleh pengguna.")

        n_total = len(records)
        act_ok = sum(1 for r in records if r["act"] == gt_activity)
        act_acc = (act_ok / n_total) * 100.0 if n_total else 0.0
        if gt_activity == "WALKING" and gt_dir != "ANY":
            dir_ok = sum(1 for r in records if r["act"] == gt_activity and r["dir"] == gt_dir)
            dir_acc = (dir_ok / n_total) * 100.0 if n_total else 0.0
        else:
            dir_acc = act_acc

        steady_recs = [r for r in records if r["elapsed"] >= steady_start_s]
        if steady_recs:
            if gt_activity == "WALKING" and gt_dir != "ANY":
                st_ok = sum(1 for r in steady_recs if r["act"] == gt_activity and r["dir"] == gt_dir)
            else:
                st_ok = sum(1 for r in steady_recs if r["act"] == gt_activity)
            steady_acc = (st_ok / len(steady_recs)) * 100.0
        else:
            steady_acc = 0.0

        print("\n" + "-" * 72)
        print(f" 📊 PRATINJAU TRIAL #{trial_no} [{slug}] (N={n_total})")
        print(f"    Akurasi Aktivitas : {act_acc:.1f}% | Aktivitas+Arah : {dir_acc:.1f}% | Steady (>={steady_start_s:.1f}s) : {steady_acc:.1f}%")
        if exp_fsm_multi and n_total:
            fsm_match = (sum(1 for r in records if r["state"] == exp_fsm_multi) / n_total) * 100.0
            print(f"    Ketepatan FSM ({exp_fsm_multi}): {fsm_match:.1f}%")
        print("-" * 72)

        reasons = []
        if n_total < 15:
            reasons.append(f"Sampel terlalu sedikit ({n_total} frame).")
        if records and max(r["n_p"] for r in records) == 0:
            reasons.append("Tidak ada manusia terdeteksi (n_persons = 0).")
        if tag == "ego_motion" and records and max(abs(r["rob_v"]) for r in records) < 0.08:
            reasons.append("Robot belum melaju (max |v_odom| < 0.08 m/s) — protokol ego-motion tidak terpicu!")
        if tag == "multi_person" and records and max(r["n_p"] for r in records) < 2:
            reasons.append("Jumlah orang terdeteksi < 2 — pastikan 2 orang berada di dalam FOV kamera.")

        decision = prompt_save_or_retry(csv_path, header, rows, reasons)
        if decision == "retry":
            continue
        if decision == "quit":
            break

        batch_stats.append((trial_no, n_total, act_acc, dir_acc, steady_acc))
        done_in_session += 1
        if not wait_next_trial(done_in_session, n_runs):
            break

    if batch_stats:
        print("\n" + "=" * 72)
        print(f" 📋 REKAP SESI UJI 4 [{slug}] ({len(batch_stats)} Trial Tersimpan):")
        for r in batch_stats:
            print(f"    Trial #{r[0]}: N={r[1]:2d} | Act={r[2]:5.1f}% | Act+Dir={r[3]:5.1f}% | Steady={r[4]:5.1f}%")
        print(f" ➡️ Rata-rata: Act={statistics.mean(r[2] for r in batch_stats):.1f}% | "
              f"Act+Dir={statistics.mean(r[3] for r in batch_stats):.1f}% | "
              f"Steady={statistics.mean(r[4] for r in batch_stats):.1f}%")
        print("=" * 72)


# =============================================================================
# UJI 5: STABILITAS FSM (HYSTERESIS & ASYMMETRIC DEBOUNCE / ANTI-CHATTERING)
# =============================================================================
def run_test_5_fsm_stability(node, out_dir: str):
    sub_dir = os.path.join(out_dir, "uji5_fsm")
    os.makedirs(sub_dir, exist_ok=True)

    modes = {
        "1": ("batas_medium", "Osilasi maju-mundur melewati batas zona MEDIUM (~2.65 m / ratio ~0.60)"),
        "2": ("batas_near", "Osilasi maju-mundur melewati batas zona NEAR (~1.87 m / ratio ~0.85)"),
    }

    print("\n" + "=" * 72)
    print(" ⚖️ UJI 5: STABILITAS FSM ANTI-CHATTERING (TARGET 5 TRIAL/BATAS)")
    for k, (slug, desc) in modes.items():
        n_done = count_existing_trials(sub_dir, f"uji5_fsm_{slug}")
        print(f"  [{k}] {slug:14s} [{n_done}/{DEFAULT_TRIALS}] — {desc}")
    print("=" * 72)

    ch = input("Pilih skenario (1-2): ").strip()
    if ch not in modes:
        print("❌ Pilihan tidak valid.")
        return

    label, desc = modes[ch]
    duration = input_float("Durasi per trial (detik)", 15.0)
    prefix = f"uji5_fsm_{label}"
    existing_cnt = count_existing_trials(sub_dir, prefix)
    rem = max(1, DEFAULT_TRIALS - existing_cnt)
    n_runs = input_int(f"Jumlah trial direkam sekarang (sudah ada {existing_cnt}/{DEFAULT_TRIALS})", rem)

    header = [
        "timestamp", "elapsed_s", "trial_no", "scenario", "ratio_active",
        "t_med", "t_near", "in_corridor", "zone",
        "raw_state_no_hyst", "fsm_state_actual", "human_nav_mode"
    ]

    batch_stats = []
    done_in_session = 0
    while done_in_session < n_runs:
        trial_no = next_trial_number(sub_dir, prefix)
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(sub_dir, f"{prefix}_t{trial_no}_{ts_str}.csv")

        countdown(3, f"{desc} — Trial #{trial_no} ({done_in_session + 1}/{n_runs})")
        print(f"🔴 MEREKAM SELAMA {duration:.1f} DETIK (20 Hz)... (Ctrl+C jika ingin batal/stop awal)\n")

        rows, fsm_states, raw_states = [], [], []
        t_start = time.time()

        try:
            while (time.time() - t_start) < duration:
                snap = node.get_snapshot()
                info = snap["info"]
                elapsed = time.time() - t_start
                if snap["info_age"] < 1.0 and info:
                    ratio = info.get("ratio")
                    t_med = float(info.get("t_med", 0.60) or 0.60)
                    t_near = float(info.get("t_near", 0.85) or 0.85)
                    in_c = bool(info.get("target_in_corridor", False))
                    zone = info.get("zone", "NONE")
                    st_actual = snap["state"]
                    st_raw = raw_state_without_hysteresis(ratio, t_med=t_med, t_near=t_near, in_corridor=in_c)

                    rows.append([
                        round(snap["t"], 3), round(elapsed, 3), trial_no, label,
                        ratio if ratio is not None else "",
                        t_med, t_near, in_c, zone, st_raw, st_actual, snap["nav_mode"]
                    ])
                    fsm_states.append(st_actual)
                    raw_states.append(st_raw)
                    r_str = f"{ratio:.3f}" if ratio is not None else " None"
                    print(f"[T{trial_no} | {elapsed:5.2f}s] r={r_str} | Zona={zone:6s} | Raw={st_raw:13s} | FSM={st_actual}")
                time.sleep(0.05)
        except KeyboardInterrupt:
            print("\n⏹️ Perekaman dihentikan lebih awal oleh pengguna.")

        raw_trans = count_state_transitions(raw_states)
        fsm_trans = count_state_transitions(fsm_states)
        red_pct = ((raw_trans - fsm_trans) / raw_trans * 100.0) if raw_trans > 0 else 0.0

        print("\n" + "-" * 72)
        print(f" 📊 PRATINJAU TRIAL #{trial_no} [{label}] (N={len(fsm_states)})")
        print(f"    Transisi Raw={raw_trans} | FSM={fsm_trans} | Reduksi Chattering={red_pct:.1f}%")
        print("-" * 72)

        reasons = []
        if len(fsm_states) < 50:
            reasons.append(f"Sampel terlalu sedikit ({len(fsm_states)} frame).")
        if raw_trans == 0:
            reasons.append("0 transisi mentah! Subjek tidak melintasi ambang batas zona saat perekaman.")

        decision = prompt_save_or_retry(csv_path, header, rows, reasons)
        if decision == "retry":
            continue
        if decision == "quit":
            break

        batch_stats.append((trial_no, raw_trans, fsm_trans, red_pct))
        done_in_session += 1
        if not wait_next_trial(done_in_session, n_runs):
            break

    if batch_stats:
        tot_raw = sum(r[1] for r in batch_stats)
        tot_fsm = sum(r[2] for r in batch_stats)
        agg_red = ((tot_raw - tot_fsm) / tot_raw * 100.0) if tot_raw > 0 else 0.0
        print("\n" + "=" * 72)
        print(f" 📋 REKAP SESI UJI 5 [{label}] ({len(batch_stats)} Trial Tersimpan):")
        for r in batch_stats:
            print(f"    Trial #{r[0]}: Raw={r[1]:2d} | FSM={r[2]:2d} | Reduksi={r[3]:5.1f}%")
        print(f" ➡️ Agregat: Raw={tot_raw} -> FSM={tot_fsm} | Reduksi Agregat={agg_red:.1f}%")
        print("=" * 72)


# =============================================================================
# UJI 6: RESPONS PEMBATASAN KECEPATAN (/cmd_vel_safe) & SIKLUS FSM 4-FASE
# (Murni modul Human-Aware Velocity Governor & FSM — tanpa evaluasi lintasan DWA)
# =============================================================================
def run_test_6_response_and_fsm_cycle(node, out_dir: str):
    sub_dir = os.path.join(out_dir, "uji6_respons_interaksi")
    os.makedirs(sub_dir, exist_ok=True)

    modes = {
        "6a": ("6a_pengereman", "Respons Pengereman & Latensi SAFE_STOP (/cmd_vel_safe, 20 Hz)"),
        "6b": ("6b_wait_singkat", "Interaksi FSM: Manusia di jalur <15 dtk lalu menyingkir -> Auto-Resume"),
        "6c": ("6c_wait_bypass", "Interaksi FSM: Manusia bertahan >=15 dtk -> WAIT_HUMAN -> BYPASS_HUMAN (<=0.20 m/s)"),
    }

    print("\n" + "=" * 72)
    print(" 🛑 UJI 6: RESPONS KECEPATAN (/cmd_vel_safe) & SIKLUS FSM (5 TRIAL/MODE)")
    for k, (slug, desc) in modes.items():
        n_done = count_existing_trials(sub_dir, f"uji6_{slug}")
        print(f"  [{k}] {slug:16s} [{n_done}/{DEFAULT_TRIALS}] — {desc}")
    print("=" * 72)

    code = input("Pilih mode (6a / 6b / 6c): ").strip().lower()
    if code not in modes:
        print("❌ Pilihan tidak valid.")
        return

    slug, desc = modes[code]
    prefix = f"uji6_{slug}"
    existing_cnt = count_existing_trials(sub_dir, prefix)
    rem = max(1, DEFAULT_TRIALS - existing_cnt)
    n_runs = input_int(f"Jumlah trial direkam sekarang (sudah ada {existing_cnt}/{DEFAULT_TRIALS})", rem)

    if code == "6a":
        duration = input_float("Durasi maks per trial (detik, bisa Ctrl+C setelah berhenti)", 20.0)
        sample_dt = 0.05  # 20 Hz
    else:
        duration = input_float("Durasi maks per trial (detik, bisa Ctrl+C setelah selesai)", 45.0)
        sample_dt = 0.10  # 10 Hz

    header = [
        "elapsed_s", "trial_no", "scenario", "human_state", "human_nav_mode",
        "activity", "direction", "distance_m",
        "cmd_vel_raw", "cmd_vel_safe", "odom_linear_v",
        "clearance_m", "info_age_s", "voice_queue"
    ]

    batch_stats = []
    done_in_session = 0
    while done_in_session < n_runs:
        trial_no = next_trial_number(sub_dir, prefix)
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(sub_dir, f"{prefix}_t{trial_no}_{ts_str}.csv")

        input(f"\nSiap Uji {code.upper()} — Trial #{trial_no} ({done_in_session + 1}/{n_runs})? Tekan ENTER untuk mulai rekam (Ctrl+C jika selesai lebih cepat)...")
        print(f"🔴 MEREKAM [{code.upper()} — Trial #{trial_no}] ({int(round(1.0 / sample_dt))} Hz)...\n")

        rows = []
        t_start = time.time()
        max_cmd_in = 0.0
        reached_safe_stop = False
        safe_stop_t = None
        c_safe_at_stop = 0.0
        first_drop_ms = None
        brake_cmd_ms = None
        brake_phys_ms = None
        stop_clearance_m = None
        min_clr = None

        t_wait_human = None
        t_bypass_start = None
        t_resume_normal = None
        max_v_bypass = 0.0
        prev_mode = None

        try:
            while (time.time() - t_start) < duration:
                snap = node.get_snapshot()
                elapsed = time.time() - t_start
                st = snap["state"]
                nav_mode = snap["nav_mode"]
                info = snap["info"]
                act = info.get("activity", "NONE")
                dr = info.get("direction", "UNKNOWN")
                dist = info.get("distance_m", "")
                c_in = snap["cmd_in"]
                c_safe = snap["cmd_safe"]
                odom_v = snap["odom_v"]
                clr = snap["clearance_m"]
                v_q = snap["voice"].get("queue_size", 0)

                max_cmd_in = max(max_cmd_in, abs(c_in))
                if clr is not None:
                    min_clr = clr if min_clr is None else min(min_clr, clr)

                rows.append([
                    round(elapsed, 3), trial_no, code, st, nav_mode, act, dr, dist,
                    round(c_in, 3), round(c_safe, 3), round(odom_v, 3),
                    round(clr, 3) if clr is not None else "",
                    round(snap["info_age"], 2), v_q
                ])

                if st == "SAFE_STOP":
                    reached_safe_stop = True
                    if safe_stop_t is None:
                        safe_stop_t = snap["t"]
                        c_safe_at_stop = abs(c_safe)
                if safe_stop_t is not None:
                    if first_drop_ms is None and abs(c_safe) < max(0.01, c_safe_at_stop - 0.01):
                        first_drop_ms = (snap["t"] - safe_stop_t) * 1000.0
                    if brake_cmd_ms is None and abs(c_safe) < 0.01:
                        brake_cmd_ms = (snap["t"] - safe_stop_t) * 1000.0
                    if brake_phys_ms is None and abs(odom_v) < 0.01:
                        brake_phys_ms = (snap["t"] - safe_stop_t) * 1000.0
                        stop_clearance_m = clr

                if (nav_mode == "WAIT_HUMAN" or st == "SAFE_STOP") and t_wait_human is None:
                    t_wait_human = elapsed
                if t_wait_human is not None:
                    if t_bypass_start is None and nav_mode == "BYPASS_HUMAN":
                        t_bypass_start = elapsed
                    if nav_mode == "BYPASS_HUMAN":
                        max_v_bypass = max(max_v_bypass, abs(c_safe))
                    if t_resume_normal is None and nav_mode == "NORMAL" and st == "NORMAL" and (elapsed - t_wait_human) > 1.0:
                        t_resume_normal = elapsed

                if nav_mode != prev_mode:
                    print(f"  >>> [T{trial_no} | {elapsed:5.2f}s] MODE: {prev_mode} -> {nav_mode} (state={st}, act={act})")
                    prev_mode = nav_mode
                elif code == "6a" or int(elapsed * 10) % 5 == 0:
                    print(
                        f"[T{trial_no} | {elapsed:5.2f}s] {st:13s} | {nav_mode:12s} | cmd_in:{c_in:4.2f} "
                        f"| safe:{c_safe:4.2f} | odom:{odom_v:4.2f} | clr:{f'{clr:.2f}m' if clr is not None else '-'}"
                    )
                time.sleep(sample_dt)
        except KeyboardInterrupt:
            print("\n⏹️ Perekaman dihentikan oleh pengguna.")

        print("\n" + "-" * 72)
        print(f" 📊 PRATINJAU TRIAL #{trial_no} [{code.upper()}] ({len(rows)} baris)")
        if code == "6a":
            print(f"    Ls2c (first drop) : {f'{first_drop_ms:.1f} ms' if first_drop_ms is not None else '-'} | "
                  f"cmd=0 : {f'{brake_cmd_ms:.1f} ms' if brake_cmd_ms is not None else '-'} | "
                  f"odom=0 : {f'{brake_phys_ms:.1f} ms' if brake_phys_ms is not None else '-'}")
            print(f"    Clearance saat stop : {f'{stop_clearance_m:.2f} m' if stop_clearance_m is not None else '-'} | "
                  f"Min Clearance : {f'{min_clr:.2f} m' if min_clr is not None else '-'}")
        else:
            dt_bypass = (t_bypass_start - t_wait_human) if (t_bypass_start is not None and t_wait_human is not None) else None
            print(f"    WAIT start={f'{t_wait_human:.2f}s' if t_wait_human is not None else '-'} | "
                  f"WAIT->BYPASS={f'{dt_bypass:.2f}s' if dt_bypass is not None else '-'} | "
                  f"v_max_bypass={max_v_bypass:.2f} m/s | Min Clr={f'{min_clr:.2f}m' if min_clr is not None else '-'}")
        print("-" * 72)

        reasons = []
        if code == "6a":
            if max_cmd_in < 0.05:
                reasons.append("Robot tidak pernah menerima perintah maju (max |cmd_vel_raw| < 0.05 m/s).")
            if not reached_safe_stop:
                reasons.append("State SAFE_STOP tidak pernah terpicu sepanjang rekaman.")
        elif code == "6b":
            if t_wait_human is None:
                reasons.append("Fase WAIT_HUMAN / SAFE_STOP tidak terpicu.")
            if t_resume_normal is None:
                reasons.append("Robot belum kembali ke mode NORMAL setelah manusia menyingkir.")
        elif code == "6c":
            if t_wait_human is None:
                reasons.append("Fase WAIT_HUMAN tidak terpicu.")
            if t_bypass_start is None:
                reasons.append("Fase BYPASS_HUMAN tidak tercapai (pastikan manusia bertahan >= 15 detik).")

        decision = prompt_save_or_retry(csv_path, header, rows, reasons)
        if decision == "retry":
            continue
        if decision == "quit":
            break

        batch_stats.append(trial_no)
        done_in_session += 1
        if not wait_next_trial(done_in_session, n_runs):
            break

    if batch_stats:
        print("\n" + "=" * 72)
        print(f" 📋 REKAP SESI UJI 6 [{code.upper()}] ({len(batch_stats)} Trial Tersimpan) Selesai!")
        print("=" * 72)


# =============================================================================
# MENU 7: CEK PROGRES PENGUMPULAN DATA (TARGET 5 TRIAL PER SKENARIO)
# =============================================================================
def show_progress_dashboard(out_dir: str):
    checklist = [
        ("Uji 1: Edge AI — Terang", "uji1_edge_ai", "uji1_edge_terang"),
        ("Uji 2: Jarak 1.50 m", "uji2_jarak", "uji2_jarak_1.50m"),
        ("Uji 2: Jarak 2.00 m", "uji2_jarak", "uji2_jarak_2.00m"),
        ("Uji 2: Jarak 2.50 m", "uji2_jarak", "uji2_jarak_2.50m"),
        ("Uji 2: Jarak 3.00 m", "uji2_jarak", "uji2_jarak_3.00m"),
        ("Uji 2: Jarak 3.50 m", "uji2_jarak", "uji2_jarak_3.50m"),
        ("Uji 3: Koridor Dalam NEAR", "uji3_koridor", "uji3_koridor_dalam_near"),
        ("Uji 3: Koridor Dalam MEDIUM", "uji3_koridor", "uji3_koridor_dalam_medium"),
        ("Uji 3: Koridor Luar Kiri", "uji3_koridor", "uji3_koridor_luar_kiri"),
        ("Uji 3: Koridor Luar Kanan", "uji3_koridor", "uji3_koridor_luar_kanan"),
        ("Uji 4: Statis STANDING", "uji4_aktivitas", "uji4_act_static_standing"),
        ("Uji 4: Statis WALK OPPOSITE", "uji4_aktivitas", "uji4_act_static_walking_opp"),
        ("Uji 4: Statis WALK SAME", "uji4_aktivitas", "uji4_act_static_walking_same"),
        ("Uji 4: Statis SITTING", "uji4_aktivitas", "uji4_act_static_sitting"),
        ("Uji 4: Ego-Motion STANDING", "uji4_aktivitas", "uji4_act_ego_standing"),
        ("Uji 4: Ego-Motion SITTING", "uji4_aktivitas", "uji4_act_ego_sitting"),
        ("Uji 4: Multi-Person (2 Orang)", "uji4_aktivitas", "uji4_act_multi_person"),
        ("Uji 5: FSM Batas MEDIUM", "uji5_fsm", "uji5_fsm_batas_medium"),
        ("Uji 5: FSM Batas NEAR", "uji5_fsm", "uji5_fsm_batas_near"),
        ("Uji 6a: Pengereman SAFE_STOP", "uji6_respons_interaksi", "uji6_6a_pengereman"),
        ("Uji 6b: Interaksi Singkat (<15s)", "uji6_respons_interaksi", "uji6_6b_wait_singkat"),
        ("Uji 6c: Interaksi Bypass (>=15s)", "uji6_respons_interaksi", "uji6_6c_wait_bypass"),
    ]

    print("\n" + "=" * 72)
    print(f" 📈 PROGRES PENGUMPULAN DATA (TARGET {DEFAULT_TRIALS} TRIAL / SKENARIO)")
    print(f" 📁 Folder: {out_dir}")
    print("=" * 72)
    completed = 0
    total_files = 0
    for label, folder, prefix in checklist:
        n = count_existing_trials(os.path.join(out_dir, folder), prefix)
        total_files += n
        status = "✅ LENGKAP" if n >= DEFAULT_TRIALS else f"⏳ kurang {DEFAULT_TRIALS - n}"
        if n >= DEFAULT_TRIALS:
            completed += 1
        print(f"  {label:34s} : {n:2d}/{DEFAULT_TRIALS}  {status}")
    print("-" * 72)
    print(f"  Skenario Lengkap: {completed}/{len(checklist)} | Total CSV Tersimpan: {total_files}")
    print("=" * 72)


# =============================================================================
# MENU 8: DIAGNOSTIK STATUS TOPIK ROS 2 PRA-UJI
# =============================================================================
def run_diagnostics(node):
    snap = node.get_snapshot()
    ages = snap["ages"]

    def fmt(age):
        return f"🟢 AKTIF ({age:.2f}s lalu)" if age < 3.0 else "🔴 TIDAK ADA DATA"

    print("\n" + "=" * 72)
    print(" 🩺 DIAGNOSTIK STATUS TOPIK ROS 2 PRA-UJI")
    print("=" * 72)
    print(f"  /human_info        : {fmt(ages['info'])} | act={snap['info'].get('activity', '-')}, d={snap['info'].get('distance_m', '-')}, FPS={snap['info'].get('fps', '-')}")
    print(f"  /human_state       : {fmt(ages['state'])} | val={snap['state']}")
    print(f"  /human_status      : {fmt(ages['status'])} | val={snap['status']}")
    print(f"  /human_nav_mode    : {fmt(ages['nav_mode'])} | val={snap['nav_mode']}")
    print(f"  /cmd_vel           : {fmt(ages['cmd_in'])} | v={snap['cmd_in']:.2f}, w={snap['cmd_w_in']:.2f}")
    print(f"  /cmd_vel_safe      : {fmt(ages['cmd_safe'])} | v={snap['cmd_safe']:.2f}, w={snap['cmd_w_safe']:.2f}")
    print(f"  /odom              : {fmt(ages['odom'])} | v={snap['odom_v']:.2f} m/s")
    clr_str = f"{snap['clearance_m']:.2f} m" if snap['clearance_m'] is not None else "-"
    print(f"  /scan_filtered     : {fmt(ages['scan'])} | D_min_clearance={clr_str}")
    print(f"  /robot_voice/status: {fmt(ages['voice'])} | connected={snap['voice'].get('connected', '-')}")
    print("=" * 72)


def main():
    parser = argparse.ArgumentParser(description="Suite Pengujian Human-Aware Behavior AMR V2 (5 Trial / Skenario)")
    parser.add_argument("--out-dir", default=None, help=f"Direktori output CSV (default: <ws>/{OUTPUT_FOLDER_NAME})")
    parser.add_argument("--progress", action="store_true", help="Tampilkan progres pengumpulan data tanpa ROS 2 lalu keluar")
    args, _ = parser.parse_known_args()

    out_dir = resolve_output_dir(args.out_dir)
    os.makedirs(out_dir, exist_ok=True)

    if args.progress:
        show_progress_dashboard(out_dir)
        return

    if not HAS_ROS2:
        print("❌ ROS 2 (rclpy) tidak tersedia di environment ini. Jalankan di Jetson/ROS 2 aktif.")
        print("   Tip: gunakan '--progress' untuk mengecek progres folder hasil uji dari terminal biasa.")
        sys.exit(1)

    rclpy.init()
    node = BehaviorTestNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print(f"\n📁 Direktori hasil uji TERBARU (terpisah dari uji lama): {out_dir}")

    try:
        while rclpy.ok():
            print("\n" + "=" * 72)
            print(" 🧪 SUITE PENGUJIAN HUMAN-AWARE BEHAVIOR AMR V2 (KONFIRMASI SIMPAN)")
            print("=" * 72)
            print("  [1] Uji 1 : Deteksi Manusia & Performa Edge AI (YOLO11n-Pose)")
            print("  [2] Uji 2 : Akurasi Estimasi Jarak Monokular & Zona Kedekatan")
            print("  [3] Uji 3 : Selektivitas Filter Koridor Tengah (In vs Outside)")
            print("  [4] Uji 4 : Klasifikasi Aktivitas, Arah, Ego-Motion & Multi-Person")
            print("  [5] Uji 5 : Stabilitas FSM (Hysteresis & Debounce / Anti-Chattering)")
            print("  [6] Uji 6 : Respons Pembatasan Kecepatan (/cmd_vel_safe) & Siklus FSM")
            print("  [7] Cek Progres Pengumpulan Data (Target 5/5 Trial per Skenario)")
            print("  [8] Diagnostik Live Status Topik ROS 2 Pra-Uji")
            print("  [0] Keluar")
            print("=" * 72)

            menu = input("Pilih mode pengujian (0-8): ").strip()
            if menu == "1":
                run_test_1_edge_ai(node, out_dir)
            elif menu == "2":
                run_test_2_distance_accuracy(node, out_dir)
            elif menu == "3":
                run_test_3_corridor_selectivity(node, out_dir)
            elif menu == "4":
                run_test_4_activity_accuracy(node, out_dir)
            elif menu == "5":
                run_test_5_fsm_stability(node, out_dir)
            elif menu == "6":
                run_test_6_response_and_fsm_cycle(node, out_dir)
            elif menu == "7":
                show_progress_dashboard(out_dir)
            elif menu == "8":
                run_diagnostics(node)
            elif menu == "0":
                break
            else:
                print("❌ Pilihan tidak dikenal.")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
