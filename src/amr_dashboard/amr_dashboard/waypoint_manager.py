#!/usr/bin/env python3
"""
=================================================================
WAYPOINT MANAGER NODE
Node ROS2 untuk mengelola misi multi-waypoint delivery.
Menerima daftar task (pickup → delivery) dan mengeksekusi
secara sequential menggunakan Nav2 NavigateToPose action.

PENTING: Tidak menggunakan rclpy.spin_until_future_complete()
di thread terpisah — karena di ROS 2 Foxy, spin_until_future_complete
akan deadlock/crash jika main thread juga menjalankan rclpy.spin().
Sebagai gantinya, menggunakan callback + threading.Event.

Fitur:
1. Thread-safe action client dengan Event synchronization
2. Support return to home (titik awal) saat cancel maupun auto return
3. Konfirmasi operator di titik pickup ("Barang Sudah Dimuat")
   dan delivery ("Barang Sudah Diambil")
4. Status publisher berkala untuk monitoring di dashboard
=================================================================
"""
import os
import json
import uuid
import time
import math
import yaml
import threading
import traceback
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from std_msgs.msg import String
from action_msgs.msg import GoalStatus


class WaypointManager(Node):
    def __init__(self):
        super().__init__('waypoint_manager')
        
        # === ACTION CLIENT untuk Nav2 ===
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # === PUBLISHERS ===
        # Status misi untuk dashboard
        self.status_pub = self.create_publisher(String, '/amr/delivery_status', 10)
        # Log stream untuk terminal dashboard
        self.log_pub = self.create_publisher(String, '/amr/delivery_log', 20)
        # Stop velocity (emergency stop)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # Voice notifications ke robot speaker (non-blocking)
        self.voice_play_pub = self.create_publisher(String, '/robot_voice/play', 10)
        self.voice_say_pub = self.create_publisher(String, '/robot_voice/say', 10)
        
        # === SUBSCRIBERS ===
        # Menerima task baru dari dashboard
        self.task_sub = self.create_subscription(
            String, '/amr/delivery_tasks', self.on_task_received, 10)
        # Menerima perintah kontrol (cancel, pause, resume)
        self.control_sub = self.create_subscription(
            String, '/amr/delivery_control', self.on_control_received, 10)
        # Menerima status human awareness untuk jeda tunggu (WAIT_HUMAN) vs bypass (BYPASS_HUMAN)
        self.human_state = 'NORMAL'
        self.human_nav_mode = 'NORMAL'
        self.last_human_nav_mode_wall = 0.0
        self.human_wait_since_wall = None
        self.human_non_stop_since_wall = None
        self.human_bypass_fallback = False
        self.human_bypass_clear_since_wall = None
        self.suspended_for_human = False
        self.safe_stop_wait_duration = 15.0
        self.bypass_clear_duration = 8.0
        self.human_goal_suspend_grace = 2.0
        self.saved_phase_before_human = None
        self.human_lock = threading.Lock()
        self.human_sub = self.create_subscription(
            String, '/human_state', self.on_human_state_received, 10)
        self.human_nav_mode_sub = self.create_subscription(
            String, '/human_nav_mode', self.on_human_nav_mode_received, 10)

        # === GATE LOKALISASI AMCL (PRE-DRIVE AUTO-ALIGN) ===
        self.amcl_align_phase = 'LOCKED'
        self.amcl_align_localized = True
        self.last_amcl_align_wall = 0.0
        self.amcl_sigma_xy = 0.0
        self.amcl_sigma_yaw = 0.0
        self.last_amcl_pose_wall = 0.0
        self.align_heading_lost_rad = 0.45  # ~25.8 deg: re-align jika arah masih menyebar
        self.amcl_align_state_sub = self.create_subscription(
            String, '/amr/amcl_alignment_state', self.on_amcl_align_state_received, 10)
        self.request_align_pub = self.create_publisher(
            String, '/amr/request_align', 10)
        amcl_qos_transient = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose_received, amcl_qos_transient)
        amcl_qos_volatile = QoSProfile(
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.amcl_pose_vol_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose_received, amcl_qos_volatile)
        
        # === CONFIGURATION (waypoints.yaml) ===
        self.home_position = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.auto_return_home = True
        self.load_config()
        
        # === STATE MANAGEMENT ===
        self.mission = None          # Misi aktif saat ini
        self.is_paused = False       # Flag pause
        self.is_cancelled = False    # Flag cancel misi
        self.is_returning_home = False # Flag saat kembali ke titik awal
        self.stop_navigation = False # Flag untuk stop goal navigasi yang sedang berjalan
        self.confirm_received = False  # Flag konfirmasi pickup/delivery
        self.current_goal_handle = None
        
        # === NAVIGATION CALLBACK STATE ===
        # Event untuk sinkronisasi antara callback dan mission thread
        self.nav_event = threading.Event()
        self.nav_result_status = None  # Hasil navigasi terakhir
        self.goal_accepted_event = threading.Event()
        self.goal_accepted = False
        
        # Timer untuk publish status berkala
        self.status_timer = self.create_timer(1.0, self.publish_status)
        
        self.get_logger().info('='*55)
        self.get_logger().info(' WAYPOINT MANAGER NODE - AKTIF')
        self.get_logger().info(f' Home Position: ({self.home_position.get("x", 0.0):.2f}, {self.home_position.get("y", 0.0):.2f})')
        self.get_logger().info(f' Auto Return Home: {self.auto_return_home}')
        self.get_logger().info(' Menunggu perintah dari dashboard...')
        self.get_logger().info('='*55)

    def log(self, level, text):
        """Kirim log ke logger ROS2 sekaligus ke dashboard terminal via /amr/delivery_log."""
        if level == 'info':
            self.get_logger().info(text)
        elif level == 'warn':
            self.get_logger().warn(text)
        elif level == 'error':
            self.get_logger().error(text)
        try:
            msg = String()
            msg.data = f'[{datetime.now().strftime("%H:%M:%S")}] {text}'
            self.log_pub.publish(msg)
        except Exception:
            pass
    
    def notify_voice(self, event_type, custom_text=None):
        """Kirim event suara ke speaker AMR via /robot_voice (non-blocking)."""
        try:
            if custom_text:
                msg = String()
                msg.data = custom_text
                self.voice_say_pub.publish(msg)
            else:
                msg = String()
                msg.data = event_type
                self.voice_play_pub.publish(msg)
        except Exception:
            pass

    def load_config(self):
        """Load home_position dan settings dari waypoints.yaml sesuai mode aktif."""
        config_paths = [
            os.path.join(os.path.expanduser('~'), 'deliver_amr', 'src', 'amr_dashboard', 'config', 'waypoints.yaml'),
            os.path.join(os.path.expanduser('~'), 'Documents', 'amr_ws', 'src', 'amr_dashboard', 'config', 'waypoints.yaml'),
            os.path.join(os.path.dirname(__file__), '..', 'config', 'waypoints.yaml'),
        ]
        try:
            from ament_index_python.packages import get_package_share_directory
            share_cfg = os.path.join(get_package_share_directory('amr_dashboard'), 'config', 'waypoints.yaml')
            config_paths.append(share_cfg)
        except Exception:
            pass

        for path in config_paths:
            if os.path.exists(path):
                try:
                    with open(path, 'r') as f:
                        cfg = yaml.safe_load(f) or {}
                    profile = cfg.get('profiles', {}).get('real', {})
                    active_map = profile.get('map_file', '') if isinstance(profile, dict) else ''
                    map_cfg = cfg.get('map_configs', {}).get(active_map, {}) if active_map else {}
                    if isinstance(map_cfg, dict) and isinstance(map_cfg.get('home_position'), dict):
                        self.home_position = map_cfg['home_position']
                    elif isinstance(profile, dict) and 'home_position' in profile:
                        self.home_position = profile['home_position']
                    elif 'home_position' in cfg:
                        self.home_position = cfg['home_position']
                    if 'settings' in cfg and 'auto_return_home' in cfg['settings']:
                        self.auto_return_home = cfg['settings']['auto_return_home']
                    self.get_logger().info(f'Loaded config dari {path} | Home: ({self.home_position.get("x", 0.0):.2f}, {self.home_position.get("y", 0.0):.2f})')
                    return
                except Exception as e:
                    self.get_logger().warn(f'Gagal membaca config {path}: {e}')
    
    def on_task_received(self, msg):
        """Menerima daftar task delivery dari dashboard (JSON string)."""
        try:
            data = json.loads(msg.data)
            tasks = data.get('tasks', [])
            
            if not tasks:
                self.log('warn', '⚠️ Daftar task kosong, diabaikan.')
                return
            
            # Jika misi sebelumnya masih berjalan, batalkan secara halus agar misi baru bisa langsung jalan
            if self.mission and self.mission['status'] == 'running':
                self.log('warn', '⚠️ Misi sebelumnya masih berjalan. Menghentikan misi lama untuk memulai misi baru...')
                self.is_cancelled = True
                self.stop_navigation = True
                self.nav_event.set()
                self.goal_accepted_event.set()
                if self.current_goal_handle:
                    try:
                        self.current_goal_handle.cancel_goal_async()
                    except Exception:
                        pass
                self.emergency_stop()
                time.sleep(0.3)
            
            # Buat misi baru
            self.mission = {
                'mission_id': str(uuid.uuid4())[:8],
                'tasks': tasks,
                'status': 'running',
                'current_task_index': 0,
                'current_phase': 'idle',
                'start_time': time.time(),
                'completed_tasks': 0,
                'total_tasks': len(tasks)
            }
            self.is_paused = False
            self.is_cancelled = False
            self.is_returning_home = False
            self.stop_navigation = False
            self.confirm_received = False
            
            self.log('info', f'🚀 MISI BARU DITERIMA: {len(tasks)} task')
            for i, t in enumerate(tasks):
                pk = t.get('pickup')
                dl = t.get('delivery') or t.get('destination') or {}
                if pk:
                    self.log('info',
                        f'   • Task {i+1}: Pickup [{pk.get("name","Pickup")}] ({pk.get("x",0):.2f}, {pk.get("y",0):.2f}) → '
                        f'Delivery [{dl.get("name","Delivery")}] ({dl.get("x",0):.2f}, {dl.get("y",0):.2f})')
                else:
                    self.log('info',
                        f'   • Task {i+1} [SEKALI ANTAR]: Langsung menuju [{dl.get("name","Tujuan")}] ({dl.get("x",0):.2f}, {dl.get("y",0):.2f})')
            
            # Mulai eksekusi di thread terpisah agar tidak blocking
            mission_thread = threading.Thread(target=self.execute_mission, daemon=True)
            mission_thread.start()
            
        except json.JSONDecodeError as e:
            self.log('error', f'❌ JSON decode error: {e}')
    
    def on_control_received(self, msg):
        """Menerima perintah kontrol: cancel, pause, resume, skip, confirm_pickup, confirm_delivery."""
        command = msg.data.strip().lower()
        
        if command == 'cancel':
            self.log('warn', '🛑 PERINTAH CANCEL DITERIMA: Menghentikan AMR langsung di tempat...')
            self.is_cancelled = True
            self.stop_navigation = True
            self.is_paused = False
            self.is_returning_home = False
            self.confirm_received = True  # Lepaskan wait loop jika sedang menunggu
            self.nav_event.set()
            self.goal_accepted_event.set()
            if self.current_goal_handle:
                try:
                    self.current_goal_handle.cancel_goal_async()
                except Exception:
                    pass
            self.emergency_stop()
            if self.mission:
                self.mission['status'] = 'cancelled'
                self.mission['current_phase'] = 'idle'
            self.publish_status()
            self.log('info', '🛑 AMR telah berhenti total di tempat. Misi dibatalkan.')
            
        elif command == 'pause':
            self.log('info', '⏸️ PERINTAH PAUSE DITERIMA: AMR berhenti sementara.')
            self.is_paused = True
            if self.current_goal_handle:
                try:
                    self.current_goal_handle.cancel_goal_async()
                except Exception:
                    pass
            self.emergency_stop()
            if self.mission and self.mission.get('status') not in ('completed', 'cancelled', 'failed', 'partial_success'):
                self.mission['status'] = 'paused'
                self.publish_status()
            
        elif command == 'resume':
            self.log('info', '▶️ PERINTAH RESUME DITERIMA: Melanjutkan misi...')
            self.is_paused = False
            if self.mission and self.mission.get('status') == 'paused':
                self.mission['status'] = 'running'
                self.publish_status()
            
        elif command == 'skip':
            self.log('warn', '⏭️ PERINTAH SKIP TASK DITERIMA: Melewati task aktif...')
            self.confirm_received = True  # Lepaskan wait loop
            self.stop_navigation = True
            self.nav_event.set()
            if self.current_goal_handle:
                try:
                    self.current_goal_handle.cancel_goal_async()
                except Exception:
                    pass
        
        elif command == 'confirm_pickup':
            self.log('info', '✓ KONFIRMASI PICKUP: Barang sudah dimuat!')
            self.confirm_received = True
        
        elif command == 'confirm_delivery':
            self.log('info', '✓ KONFIRMASI DELIVERY: Barang sudah diambil!')
            self.confirm_received = True
        
        elif command == 'reload_config':
            self.log('info', '↻ RELOAD CONFIG: Memperbarui konfigurasi mode & home position...')
            self.load_config()

    def on_human_state_received(self, msg):
        """Menerima status human awareness dari human_awareness_node."""
        new_state = msg.data.strip().upper()
        with self.human_lock:
            if new_state == self.human_state:
                return
            self.human_state = new_state
        self._sync_human_mission_phase()

    def on_human_nav_mode_received(self, msg):
        """Menerima mode otoritatif WAIT_HUMAN / BYPASS_HUMAN / REDUCED_SPEED / NORMAL dari adaptive_velocity_node."""
        new_mode = msg.data.strip().upper()
        with self.human_lock:
            changed = (new_mode != self.human_nav_mode)
            self.human_nav_mode = new_mode
            self.last_human_nav_mode_wall = time.time()
            # Sinkronkan timer fallback agar tidak pernah tertinggal jika adaptive node aktif
            if new_mode == 'WAIT_HUMAN':
                self.human_bypass_fallback = False
                self.human_bypass_clear_since_wall = None
                if self.human_wait_since_wall is None:
                    self.human_wait_since_wall = time.time()
            elif new_mode == 'BYPASS_HUMAN':
                self.human_bypass_fallback = True
                self.human_bypass_clear_since_wall = None
            elif new_mode == 'NORMAL':
                self.human_bypass_fallback = False
                self.human_wait_since_wall = None
                self.human_non_stop_since_wall = None
                self.human_bypass_clear_since_wall = None
        if changed:
            self._sync_human_mission_phase()

    def on_amcl_align_state_received(self, msg):
        """Menerima fase penguncian AMCL (/amr/amcl_alignment_state) dari adaptive_velocity_node."""
        raw = (msg.data or '').strip()
        if not raw:
            return
        try:
            payload = json.loads(raw)
        except Exception:
            return
        phase = str(payload.get('phase', '')).strip().upper()
        if not phase:
            return
        now = time.time()
        with self.human_lock:
            self.amcl_align_phase = phase
            self.amcl_align_localized = bool(payload.get('localized', phase == 'LOCKED'))
            self.last_amcl_align_wall = now
            if 'sigma_xy' in payload:
                self.amcl_sigma_xy = float(payload['sigma_xy'])
            if 'sigma_yaw_deg' in payload:
                self.amcl_sigma_yaw = math.radians(float(payload['sigma_yaw_deg']))

    def on_amcl_pose_received(self, msg):
        """Pantau ketidakpastian posisi & orientasi (sigma) AMCL terbaru."""
        cov = msg.pose.covariance
        if len(cov) < 36:
            return
        sigma_x = math.sqrt(max(0.0, float(cov[0])))
        sigma_y = math.sqrt(max(0.0, float(cov[7])))
        sigma_yaw = math.sqrt(max(0.0, float(cov[35])))
        with self.human_lock:
            self.amcl_sigma_xy = max(sigma_x, sigma_y)
            self.amcl_sigma_yaw = sigma_yaw
            self.last_amcl_pose_wall = time.time()

    def _wait_for_amcl_alignment(self):
        """
        Tunggu penguncian orientasi & posisi awal AMCL sebelum mengirim goal Nav2
        agar robot tidak langsung melenceng karena hadap awal tidak sesuai peta.
        Tidak memblokir koridor simetris pada sigma_xy ~0.19m jika yaw sudah terkunci.
        """
        align_requested_at = None
        saw_align_active = False
        last_log_wall = 0.0
        waited = False
        wait_start = time.time()

        while not self.stop_navigation and not self.is_cancelled:
            now = time.time()
            with self.human_lock:
                phase = self.amcl_align_phase
                align_age = (now - self.last_amcl_align_wall) if self.last_amcl_align_wall > 0.0 else None
                pose_age = (now - self.last_amcl_pose_wall) if self.last_amcl_pose_wall > 0.0 else None
                sigma_xy = self.amcl_sigma_xy
                sigma_yaw = self.amcl_sigma_yaw

            align_active = (align_age is not None and align_age < 4.0 and phase != 'LOCKED')
            if align_active:
                saw_align_active = True

            # Setelah satu siklus alignment selesai menuju LOCKED, langsung lanjut tanpa loop ulang
            if not align_active and saw_align_active:
                self.log(
                    'info',
                    f'✅ AMCL siap (sigma_xy={sigma_xy:.2f}m, sigma_yaw={math.degrees(sigma_yaw):.1f}°). Mengirim goal Nav2.'
                )
                return True

            heading_lost = (
                not align_active
                and align_requested_at is None
                and pose_age is not None
                and pose_age < 10.0
                and sigma_yaw > self.align_heading_lost_rad
            )

            if not align_active and not heading_lost:
                if waited:
                    self.log(
                        'info',
                        f'✅ AMCL siap (sigma_xy={sigma_xy:.2f}m, sigma_yaw={math.degrees(sigma_yaw):.1f}°). Mengirim goal Nav2.'
                    )
                return True

            if heading_lost:
                align_requested_at = now
                align_msg = String()
                align_msg.data = 'align'
                self.request_align_pub.publish(align_msg)
                self.log(
                    'info',
                    f'🧭 Sebaran arah AMCL terlalu lebar (sigma_yaw={math.degrees(sigma_yaw):.1f}°). Meminta penguncian orientasi sebelum jalan...'
                )

            if align_requested_at is not None and not align_active and (now - align_requested_at) > 1.5:
                self.log('warn', '⚠️ adaptive_velocity_node tidak merespons permintaan auto-align; melanjutkan navigasi.')
                return True

            if (now - wait_start) > 25.0:
                self.log(
                    'warn',
                    f'⚠️ Timeout menunggu kunci AMCL ({phase}, sigma_yaw={math.degrees(sigma_yaw):.1f}°); melanjutkan navigasi.'
                )
                return True

            waited = True
            if (now - last_log_wall) >= 4.0:
                last_log_wall = now
                self.log(
                    'info',
                    f'🧭 Menunggu AMCL mengunci posisi & orientasi (fase={phase}, sigma_yaw={math.degrees(sigma_yaw):.1f}°)...'
                )
            time.sleep(0.2)

        return False

    def _effective_human_mode(self):
        """Kembalikan mode navigasi manusia saat ini: WAIT_HUMAN, BYPASS_HUMAN, REDUCED_SPEED, atau NORMAL."""
        now = time.time()
        with self.human_lock:
            if self.last_human_nav_mode_wall > 0.0 and (now - self.last_human_nav_mode_wall) < 2.5:
                return self.human_nav_mode

            state = self.human_state
            if state == 'SAFE_STOP':
                self.human_non_stop_since_wall = None
                if self.human_bypass_fallback:
                    self.human_bypass_clear_since_wall = None
                    return 'BYPASS_HUMAN'
                if self.human_wait_since_wall is None:
                    self.human_wait_since_wall = now
                if (now - self.human_wait_since_wall) >= self.safe_stop_wait_duration:
                    self.human_bypass_fallback = True
                    self.human_bypass_clear_since_wall = None
                    return 'BYPASS_HUMAN'
                return 'WAIT_HUMAN'

            if state == 'REDUCED_SPEED':
                if self.human_bypass_fallback:
                    self.human_bypass_clear_since_wall = None
                    return 'BYPASS_HUMAN'
                if self.human_wait_since_wall is not None:
                    if self.human_non_stop_since_wall is None:
                        self.human_non_stop_since_wall = now
                    elif (now - self.human_non_stop_since_wall) >= 4.0:
                        self.human_wait_since_wall = None
                        self.human_non_stop_since_wall = None
                return 'REDUCED_SPEED'

            self.human_wait_since_wall = None
            self.human_non_stop_since_wall = None
            if self.human_bypass_fallback:
                if self.human_bypass_clear_since_wall is None:
                    self.human_bypass_clear_since_wall = now
                elif (now - self.human_bypass_clear_since_wall) >= self.bypass_clear_duration:
                    self.human_bypass_fallback = False
                    self.human_bypass_clear_since_wall = None
                    return 'NORMAL'
                return 'BYPASS_HUMAN'
            return 'NORMAL'

    def _sync_human_mission_phase(self):
        """Sinkronkan fase misi dashboard dengan WAIT_HUMAN vs BYPASS_HUMAN/NORMAL."""
        if not self.mission or self.mission['status'] != 'running':
            return
        mode = self._effective_human_mode()
        active_phases = ('navigating_pickup', 'navigating_delivery', 'returning_home')
        if mode == 'WAIT_HUMAN':
            if self.mission['current_phase'] in active_phases:
                self.saved_phase_before_human = self.mission['current_phase']
                self.mission['current_phase'] = 'waiting_human'
                self.get_logger().info('🚶 [HUMAN AWARE] Terdeteksi SAFE_STOP (WAIT_HUMAN): AMR berhenti menunggu manusia lewat.')
                self.publish_status()
        else:
            if self.mission['current_phase'] == 'waiting_human':
                restored = self.saved_phase_before_human or 'navigating_pickup'
                self.mission['current_phase'] = restored
                if mode == 'BYPASS_HUMAN':
                    self.get_logger().info(f'🚶 [HUMAN AWARE] Manusia diam > 15s (BYPASS_HUMAN): AMR beralih melewati via costmap ({restored}).')
                else:
                    self.get_logger().info(f'✅ [HUMAN AWARE] Jalur aman ({mode}): AMR melanjutkan navigasi ({restored}).')
                self.publish_status()
    
    def emergency_stop(self):
        """Kirim cmd_vel zero untuk stop AMR."""
        stop = Twist()
        self.cmd_vel_pub.publish(stop)
    
    def execute_mission(self):
        """Eksekusi semua task dalam misi secara sequential."""
        if not self.mission:
            return
        
        tasks = self.mission['tasks']
        
        for i, task in enumerate(tasks):
            if self.is_cancelled:
                self.log('warn', '🛑 Misi DIBATALKAN oleh operator. Menghentikan antrian task.')
                break
            
            # Tunggu jika di-pause
            while self.is_paused and not self.is_cancelled:
                self.mission['status'] = 'paused'
                time.sleep(0.5)
            
            if self.is_cancelled:
                break
            
            self.mission['status'] = 'running'
            self.mission['current_task_index'] = i
            
            pickup = task.get('pickup')
            delivery = task.get('delivery') or task.get('destination')
            is_direct = (pickup is None) or (task.get('type') == 'direct')
            
            # === FASE 1: Navigasi ke titik PICKUP (Hanya jika mode Antar-Jemput standar) ===
            if not is_direct:
                self.log('info', f'--- Task {i+1}/{len(tasks)}: Menuju pickup [{pickup["name"]}] ({pickup["x"]:.2f}, {pickup["y"]:.2f}) ---')
                self.mission['current_phase'] = 'navigating_pickup'
                self.publish_status()
                
                success = self.navigate_to_point(
                    pickup['x'], pickup['y'], pickup.get('yaw', 0.0))
                
                if self.is_cancelled:
                    break
                
                if not success:
                    self.log('error', f'❌ Gagal mencapai pickup [{pickup["name"]}]. Melewati task ini.')
                    task['status'] = 'failed'
                    continue
                
                # Sampai di pickup — tunggu konfirmasi dari operator
                self.mission['current_phase'] = 'waiting_pickup'
                self.confirm_received = False
                self.publish_status()
                self.log('info', f'📍 SAMPAI di titik pickup [{pickup["name"]}]. Menunggu konfirmasi: "Barang Sudah Dimuat"...')
                self.notify_voice('pickup', f"Pickup tiba di titik {pickup['name']}. Silakan muat barang.")
                
                # Tunggu operator tekan tombol "Barang Sudah Dimuat"
                while not self.confirm_received and not self.is_cancelled:
                    time.sleep(0.3)
                
                if self.is_cancelled:
                    break
                
                self.log('info', f'✅ Konfirmasi pickup diterima! Lanjut menuju delivery [{delivery["name"]}] ({delivery["x"]:.2f}, {delivery["y"]:.2f})')
                
                # Tunggu jika di-pause
                while self.is_paused and not self.is_cancelled:
                    time.sleep(0.5)
                
                if self.is_cancelled:
                    break
            else:
                self.log('info', f'--- Task {i+1}/{len(tasks)} [SEKALI ANTAR]: Langsung menuju tujuan [{delivery["name"]}] ({delivery["x"]:.2f}, {delivery["y"]:.2f}) ---')
            
            # === FASE 2: Navigasi ke titik DELIVERY / TUJUAN ===
            phase_label = 'navigating_delivery'
            self.mission['current_phase'] = phase_label
            self.publish_status()
            
            success = self.navigate_to_point(
                delivery['x'], delivery['y'], delivery.get('yaw', 0.0))
            
            if self.is_cancelled:
                break
            
            if not success:
                self.log('error', f'❌ Gagal mencapai tujuan [{delivery["name"]}].')
                task['status'] = 'failed'
                continue
            
            # Sampai di tujuan — tunggu konfirmasi dari operator
            self.mission['current_phase'] = 'waiting_delivery'
            self.confirm_received = False
            self.publish_status()
            if is_direct:
                self.log('info', f'📍 SAMPAI di titik tujuan [{delivery["name"]}]. Menunggu konfirmasi: "Selesai / Konfirmasi Sampai"...')
                self.notify_voice('arrival', f"Robot sudah sampai di titik {delivery['name']}.")
            else:
                self.log('info', f'📍 SAMPAI di titik delivery [{delivery["name"]}]. Menunggu konfirmasi: "Barang Sudah Diambil"...')
                self.notify_voice('arrival', f"Deliver tiba di titik {delivery['name']}. Silakan ambil barang.")
            
            # Tunggu operator tekan tombol konfirmasi
            while not self.confirm_received and not self.is_cancelled:
                time.sleep(0.3)
            
            if self.is_cancelled:
                break
            
            self.log('info', f'✅ Konfirmasi tujuan [{delivery["name"]}] diterima!')
            task['status'] = 'completed'
            self.mission['completed_tasks'] = i + 1
            if is_direct:
                self.log('info', f'✓ Task {i+1}/{len(tasks)} SELESAI: Langsung ke {delivery["name"]}')
            else:
                self.log('info', f'✓ Task {i+1}/{len(tasks)} SELESAI: {pickup["name"]} → {delivery["name"]}')
        
        # === PROSES SETELAH TASK SELESAI ATAU DIBATALKAN ===
        if self.is_cancelled:
            if self.mission:
                self.mission['status'] = 'cancelled'
                self.mission['current_phase'] = 'idle'
            self.emergency_stop()
            self.publish_status()
            self.log('warn', '🛑 Misi dihentikan (DIBATALKAN). AMR tetap siaga di posisi saat ini.')
            
        else:
            completed_cnt = self.mission.get('completed_tasks', 0) if self.mission else 0
            total_cnt = len(tasks)
            
            # Jika TIDAK ADA task yang sukses sama sekali (misal titik gagal dijangkau)
            if completed_cnt == 0:
                self.log('error', f'⚠️ Semua task ({total_cnt}) gagal dijalankan oleh Nav2! AMR BERHENTI di tempat demi keamanan.')
                if self.mission:
                    self.mission['status'] = 'failed'
                    self.mission['current_phase'] = 'idle'
                self.emergency_stop()
                self.publish_status()
                return

            if self.auto_return_home:
                self.log('info', f'🏠 Eksekusi task selesai ({completed_cnt}/{total_cnt} sukses). Mengarahkan AMR kembali ke Home...')
                if self.mission:
                    self.mission['status'] = 'running'
                    self.mission['current_phase'] = 'returning_home'
                self.publish_status()
                
                self.is_returning_home = True
                self.stop_navigation = False
                time.sleep(0.5)
                
                home_x = self.home_position.get('x', 0.0)
                home_y = self.home_position.get('y', 0.0)
                home_yaw = self.home_position.get('yaw', 0.0)
                
                self.log('info', f'📍 Navigasi kembali ke Home: ({home_x:.2f}, {home_y:.2f}, yaw={home_yaw:.2f})')
                home_success = self.navigate_to_point(home_x, home_y, home_yaw)
                self.is_returning_home = False
                
                if self.mission:
                    self.mission['status'] = 'completed' if completed_cnt == total_cnt else 'partial_success'
                    self.mission['current_phase'] = 'idle'
                self.publish_status()
                
                if home_success:
                    self.log('info', '🎉 AMR telah kembali ke Home. Misi selesai dengan sukses!')
                    self.notify_voice('home', "Misi selesai. Robot telah di titik awal.")
                else:
                    self.log('warn', '⚠️ AMR tidak dapat mencapai koordinat Home (mungkin terhalang). Misi diselesaikan di posisi saat ini.')
            else:
                if self.mission:
                    self.mission['status'] = 'completed' if completed_cnt == total_cnt else 'partial_success'
                    self.mission['current_phase'] = 'idle'
                self.publish_status()
                self.log('info', '🎉 Semua task selesai! (Auto return home nonaktif, AMR standby).')
    
    # === CALLBACK-BASED NAVIGATION (Thread-safe untuk ROS 2 Foxy) ===
    
    def _goal_response_callback(self, future):
        """Callback saat goal response diterima dari Nav2."""
        try:
            goal_handle = future.result()
            if not goal_handle or not goal_handle.accepted:
                self.log('warn', '⚠️ Goal DITOLAK oleh Nav2! (Cek apakah posisi target di dalam dinding/rintangan)')
                self.goal_accepted = False
                self.goal_accepted_event.set()
                return
            
            self.log('info', '🚀 Goal DITERIMA Nav2. AMR sedang bergerak menuju target...')
            self.current_goal_handle = goal_handle
            self.goal_accepted = True
            self.goal_accepted_event.set()
            
            # Request result — ini juga callback-based
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self._goal_result_callback)
        except Exception as e:
            self.log('error', f'❌ Error di _goal_response_callback: {e}')
            self.goal_accepted = False
            self.goal_accepted_event.set()
    
    def _goal_result_callback(self, future):
        """Callback saat navigasi selesai (berhasil/gagal/dibatalkan)."""
        try:
            result = future.result()
            self.current_goal_handle = None
            waiting_human_now = (self._effective_human_mode() == 'WAIT_HUMAN')
            
            if result and result.status == GoalStatus.STATUS_SUCCEEDED:
                self.log('info', '✅ Navigasi BERHASIL mencapai target!')
                self.nav_result_status = 'succeeded'
            elif result and result.status == GoalStatus.STATUS_CANCELED:
                if self.suspended_for_human or waiting_human_now or self.is_paused:
                    self.nav_result_status = 'paused_wait'
                else:
                    self.log('warn', '🛑 Navigasi DIBATALKAN.')
                    self.nav_result_status = 'canceled'
            elif result and result.status == GoalStatus.STATUS_ABORTED:
                if self.suspended_for_human or waiting_human_now:
                    self.log('info', '🚶 Nav2 dijeda sementara karena menunggu manusia lewat (WAIT_HUMAN)...')
                    self.nav_result_status = 'paused_wait'
                else:
                    self.log('error', '⚠️ Navigasi Nav2 GAGAL/ABORTED! Jalur terhalang atau robot tidak dapat menemukan jalur yang valid.')
                    self.nav_result_status = 'failed'
            else:
                self.log('warn', f'⚠️ Navigasi selesai dengan status code: {result.status if result else "None"}.')
                self.nav_result_status = 'failed'
        except Exception as e:
            self.log('error', f'❌ Error di _goal_result_callback: {e}')
            self.nav_result_status = 'failed'
        
        # Signal bahwa navigasi selesai
        self.nav_event.set()
    
    def navigate_to_point(self, x, y, yaw=0.0):
        """
        Navigasi ke satu titik menggunakan Nav2 NavigateToPose action.
        - Saat WAIT_HUMAN (0-15s): menjeda/cancel goal Nav2 setelah grace 2s agar
          SimpleProgressChecker (movement_time_allowance) & Spin recovery tidak aktif.
        - Saat jalur bebas ATAU manusia diam >= 15s (BYPASS_HUMAN): langsung mengirim
          ulang goal Nav2 agar A* + DWB menghindar/melewati lewat costmap.
        """
        self.stop_navigation = False
        self.suspended_for_human = False
        bypass_abort_retries = 0

        while not self.stop_navigation and not self.is_cancelled:
            # 1. Jika sedang Pause atau WAIT_HUMAN (fase tunggu 0-15s), tahan pengiriman goal
            mode_now = self._effective_human_mode()
            if self.is_paused or mode_now == 'WAIT_HUMAN':
                self._sync_human_mission_phase()
                self.log('info', '🚶 Menunggu jalur bebas dari manusia (atau masuk mode bypass 15s) / status Pause selesai...')
                while not self.stop_navigation and not self.is_cancelled:
                    mode_now = self._effective_human_mode()
                    if not self.is_paused and mode_now != 'WAIT_HUMAN':
                        break
                    time.sleep(0.2)
                if self.stop_navigation or self.is_cancelled:
                    return False
                if self.mission and self.mission.get('status') == 'paused':
                    self.mission['status'] = 'running'
                    self.publish_status()
                self._sync_human_mission_phase()
                if mode_now == 'BYPASS_HUMAN':
                    self.log('info', '🚶 [HUMAN AWARE] Manusia masih di jalur >= 15s (BYPASS_HUMAN): Mengirim ulang goal Nav2 untuk melewati lewat costmap...')
                else:
                    self.log('info', f'✅ Jalur kembali aman ({mode_now}): Melanjutkan pengiriman goal ke Nav2...')

            # 1b. Pastikan orientasi & posisi awal AMCL sudah terkunci sebelum kirim goal Nav2
            if not self._wait_for_amcl_alignment():
                return False
            mode_now = self._effective_human_mode()
            if self.is_paused or mode_now == 'WAIT_HUMAN':
                continue

            # 2. Tunggu action server tersedia
            server_ready = False
            for _ in range(20):  # 20 x 0.5s = 10s timeout
                if self.stop_navigation or self.is_cancelled:
                    return False
                if self.nav_client.wait_for_server(timeout_sec=0.5):
                    server_ready = True
                    break

            if not server_ready:
                self.log('error', '❌ Nav2 action server (/navigate_to_pose) TIDAK TERSEDIA! Pastikan proses Navigasi sudah aktif di dashboard.')
                return False

            # 3. Buat goal (stamp=0 agar TF2 menggunakan latest transform baik di mode Sim maupun Real)
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = rclpy.time.Time().to_msg()
            goal.pose.pose.position.x = float(x)
            goal.pose.pose.position.y = float(y)
            goal.pose.pose.position.z = 0.0

            qz = math.sin(float(yaw) / 2.0)
            qw = math.cos(float(yaw) / 2.0)
            goal.pose.pose.orientation.z = qz
            goal.pose.pose.orientation.w = qw

            self.log('info', f'📍 Mengarahkan Nav2 ke ({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.1f}°)...')

            # Reset events
            self.nav_event.clear()
            self.goal_accepted_event.clear()
            self.goal_accepted = False
            self.nav_result_status = None
            self.suspended_for_human = False

            # Kirim goal dengan callback
            send_goal_future = self.nav_client.send_goal_async(goal)
            send_goal_future.add_done_callback(self._goal_response_callback)

            # Tunggu goal diterima/ditolak (max 15 detik)
            start_wait = time.time()
            while not self.goal_accepted_event.is_set():
                if self.stop_navigation or self.is_cancelled:
                    return False
                if time.time() - start_wait > 15.0:
                    self.log('warn', '⚠️ Timeout menunggu respon goal dari Nav2 action server!')
                    return False
                self.goal_accepted_event.wait(timeout=0.5)

            if not self.goal_accepted:
                return False

            # 4. Pantau perjalanan menuju target.
            # Jika WAIT_HUMAN bertahan >= human_goal_suspend_grace (2.0s), batalkan goal Nav2 sementara
            # agar robot tidak dihitung diam oleh SimpleProgressChecker / melakukan recovery Spin 90 derajat.
            wait_human_since = None

            while not self.nav_event.is_set():
                if self.stop_navigation or self.is_cancelled:
                    return False

                if self.is_paused:
                    self.suspended_for_human = True
                    if self.current_goal_handle:
                        try:
                            self.current_goal_handle.cancel_goal_async()
                        except Exception:
                            pass
                    self.emergency_stop()
                    break

                mode_now = self._effective_human_mode()
                if mode_now == 'WAIT_HUMAN':
                    if wait_human_since is None:
                        wait_human_since = time.time()
                    elif (time.time() - wait_human_since) >= self.human_goal_suspend_grace:
                        self.log(
                            'info',
                            '⏸️ [HUMAN AWARE] Manusia masih di jalur >= 2s: Menjeda goal Nav2 agar movement_time_allowance & Spin tidak aktif selama menunggu 15s...'
                        )
                        self.suspended_for_human = True
                        if self.current_goal_handle:
                            try:
                                self.current_goal_handle.cancel_goal_async()
                            except Exception:
                                pass
                        self.emergency_stop()
                        self._sync_human_mission_phase()
                        break
                else:
                    wait_human_since = None

                self.nav_event.wait(timeout=0.25)

            if self.stop_navigation or self.is_cancelled:
                return False

            if self.suspended_for_human:
                self.nav_event.wait(timeout=1.5)
                self.suspended_for_human = False
                continue

            if self.nav_result_status == 'succeeded':
                return True

            if self.nav_result_status == 'paused_wait' or self.is_paused or self._effective_human_mode() == 'WAIT_HUMAN':
                continue

            if self._effective_human_mode() == 'BYPASS_HUMAN' and bypass_abort_retries < 1:
                bypass_abort_retries += 1
                self.log('warn', '🔄 [HUMAN AWARE] Jalur bypass sedang disesuaikan costmap, mencoba replan sekali lagi...')
                time.sleep(1.0)
                continue

            return False

        return False
    
    def publish_status(self):
        """Publish status misi ke topic untuk dashboard."""
        status = {
            'mission': None,
            'timestamp': time.time()
        }
        
        if self.mission:
            status['mission'] = {
                'mission_id': self.mission['mission_id'],
                'status': self.mission['status'],
                'current_task_index': self.mission['current_task_index'],
                'current_phase': self.mission['current_phase'],
                'completed_tasks': self.mission['completed_tasks'],
                'total_tasks': self.mission['total_tasks'],
                'elapsed_time': time.time() - self.mission['start_time'],
                'tasks': self.mission['tasks']
            }
        
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)
    
    def get_status_dict(self):
        """Return status sebagai dictionary (untuk REST API)."""
        if self.mission:
            return {
                'mission_id': self.mission['mission_id'],
                'status': self.mission['status'],
                'current_task_index': self.mission['current_task_index'],
                'current_phase': self.mission['current_phase'],
                'completed_tasks': self.mission['completed_tasks'],
                'total_tasks': self.mission['total_tasks'],
                'elapsed_time': time.time() - self.mission['start_time'],
                'tasks': self.mission['tasks']
            }
        return {'status': 'idle', 'current_phase': 'idle'}


def main(args=None):
    if 'ROS_DOMAIN_ID' not in os.environ:
        os.environ['ROS_DOMAIN_ID'] = '0'
    if 'ROS_LOCALHOST_ONLY' not in os.environ:
        os.environ['ROS_LOCALHOST_ONLY'] = '0'
    rclpy.init(args=args)
    node = WaypointManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Waypoint Manager dimatikan.')
    except Exception as exc:
        node.get_logger().error(
            f'Waypoint Manager crash tidak terduga: {exc}\n{traceback.format_exc()}'
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
