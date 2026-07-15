#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""autonav_sim.py: Robotaksi otonom surus simülasyonunu ve otonomi yığınını tek komutla baslatan,
hedefe gitmesi icin koordinat alan ve sureci izleyen yardimci test script'i.
"""

import os
import sys
import time
import argparse
from collections import deque
import fcntl
import re
import select
import subprocess
import signal
import tempfile
import traceback

BANNER = """
==================================================================
              ROBOTAKSI SIMULASYON VE OTONOMI BAŞLATICI
==================================================================
"""

# Global process variables for cleanup
gazebo_process = None
autonomy_process = None
waypoint_process = None
monitor_process = None
monitor_log = None
rviz_process = None
lane_debug_process = None
sim_log = None
auto_log = None
rviz_log = None
lane_debug_log = None
monitor_temp_path = None
run_lock = None
_cleanup_started = False

LOCK_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "log",
    "autonav_sim.lock",
)


class HarnessError(RuntimeError):
    """Test harness'ının kontrollü çalışma zamanı hatası."""


class HarnessAlreadyRunning(HarnessError):
    """Aynı anda yalnızca bir harness çalışmasına izin verilir."""


def _read_float_parameter(config_path, parameter_name):
    """Basit ROS parametre YAML'ından zorunlu bir kayan noktalı değeri okur."""
    pattern = re.compile(
        rf"^\s*{re.escape(parameter_name)}\s*:\s*"
        r"([-+]?(?:\d+(?:\.\d*)?|\.\d+))\s*(?:#.*)?$"
    )
    with open(config_path, encoding="utf-8") as config_file:
        for line in config_file:
            match = pattern.match(line)
            if match:
                return float(match.group(1))
    raise HarnessError(
        f"Zorunlu '{parameter_name}' ayarı bulunamadı: {config_path}")


MONITOR_CODE = """
import math
import os
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (
    QoSProfile,
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSReliabilityPolicy,
)
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from rt_msgs.msg import SystemState, LaneInfo, RouteBlockage
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from std_msgs.msg import UInt32

class MonitorNode(Node):
    def __init__(self):
        super().__init__('sim_monitor')
        odometry_topic = os.environ.get(
            'ROBOTAKSI_ODOMETRY_TOPIC', '/odometry/filtered')
        self.mission_front_offset = float(
            os.environ['ROBOTAKSI_MISSION_FRONT_OFFSET_M'])
        
        state_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        clock_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        
        self.state_sub = self.create_subscription(
            SystemState,
            '/decision/system_state',
            self.state_callback,
            state_qos
        )

        self.route_progress_sub = self.create_subscription(
            UInt32,
            '/planning/route_progress',
            self.route_progress_callback,
            state_qos
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            odometry_topic,
            self.odom_callback,
            10
        )
        
        self.nav2_sub = self.create_subscription(
            Twist,
            '/control/nav2_cmd_vel',
            self.nav2_callback,
            10
        )

        self.clock_sub = self.create_subscription(
            Clock,
            '/clock',
            self.clock_callback,
            clock_qos
        )

        # Serit-takibi saglik telemetrisi (2026-07-14): /perception/lane.valid orani, virajda
        # serit tespitinin ne siklikta devre disi kaldigini canli gosterir.
        self.lane_sub = self.create_subscription(
            LaneInfo,
            '/perception/lane',
            self.lane_callback,
            10
        )
        # Plan/rota basarisizligi olaylari: decision_node her Nav2 hedef reddinde (or. kod=305
        # "Start occupied") bir RouteBlockage yayinlar - bunlari ayri olay satiri olarak bildiririz.
        self.blockage_sub = self.create_subscription(
            RouteBlockage,
            '/planning/route_blockage',
            self.blockage_callback,
            10
        )

        self.state = "UNKNOWN"
        self.x = 0.0
        self.y = 0.0
        self.nav2_speed = 0.0
        self.last_clock_ns = None
        self.odom_ready = False
        self.nav2_ready = False
        self.bt_state = None
        self.bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self.bt_state_future = None
        self.navigate_to_pose_client = None
        self.navigate_through_poses_client = None
        self.action_readiness = None
        self.route_progress = 0
        self.lane_last_valid = True
        self.lane_total = 0
        self.lane_valid_count = 0
        
        self.state_map = {
            0: "EMERGENCY",
            1: "MANUAL",
            2: "START",
            3: "NAVIGATING",
            4: "SIGN_DETECT",
            5: "SIGN_ACTION",
            6: "PARKING",
            7: "WAIT_FOR_PASSENGER",
            8: "FINISH"
        }
        
        # Başlangıç denetimi duvar saatiyle çalışan bu düğümde kalır; bozuk /clock Nav2
        # teşhisinin kendisini durduramaz.
        self.startup_timer = self.create_timer(0.5, self.probe_startup)
        self.create_timer(0.2, self.print_stats)
        print('PROBE_READY', flush=True)

    def state_callback(self, msg):
        self.state = self.state_map.get(msg.state, f"UNKNOWN({msg.state})")

    def route_progress_callback(self, msg):
        self.route_progress = int(msg.data)

    def odom_callback(self, msg):
        pose = msg.pose.pose
        siny_cosp = 2.0 * (
            pose.orientation.w * pose.orientation.z
            + pose.orientation.x * pose.orientation.y)
        cosy_cosp = 1.0 - 2.0 * (
            pose.orientation.y * pose.orientation.y
            + pose.orientation.z * pose.orientation.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        self.x = pose.position.x + self.mission_front_offset * math.cos(yaw)
        self.y = pose.position.y + self.mission_front_offset * math.sin(yaw)
        if not self.odom_ready:
            self.odom_ready = True
            print('ODOM_READY', flush=True)

    def nav2_callback(self, msg):
        self.nav2_speed = msg.linear.x

    def clock_callback(self, msg):
        current_ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if self.last_clock_ns is None:
            print(f"CLOCK_READY|{current_ns}", flush=True)
        if self.last_clock_ns is not None and current_ns < self.last_clock_ns:
            print(f"CLOCK_ERROR|{self.last_clock_ns}|{current_ns}", flush=True)
        self.last_clock_ns = current_ns

    def publish_bt_state(self, state_id, label):
        state = (state_id, label)
        if state != self.bt_state:
            self.bt_state = state
            print(f"LIFECYCLE|bt_navigator|{state_id}|{label}", flush=True)

    def probe_startup(self):
        if self.nav2_ready:
            return

        if self.bt_state_future is not None and self.bt_state_future.done():
            try:
                result = self.bt_state_future.result()
                self.publish_bt_state(
                    result.current_state.id,
                    result.current_state.label,
                )
            except Exception:
                self.publish_bt_state(-2, 'query_error')
            self.bt_state_future = None

        if self.bt_state_future is None:
            if self.bt_state_client.service_is_ready():
                self.bt_state_future = self.bt_state_client.call_async(GetState.Request())
            else:
                self.publish_bt_state(-1, 'service_unavailable')

        if self.bt_state is None or self.bt_state[0] != 3:
            return

        # Action istemcileri lifecycle tamamlanmadan oluşturulmaz; başlangıç DDS keşif yükü
        # controller_server'ın kendi action sunucusuyla yarışmaz.
        if self.navigate_to_pose_client is None:
            self.navigate_to_pose_client = ActionClient(
                self, NavigateToPose, '/navigate_to_pose')
            self.navigate_through_poses_client = ActionClient(
                self, NavigateThroughPoses, '/navigate_through_poses')

        readiness = (
            self.navigate_to_pose_client.server_is_ready(),
            self.navigate_through_poses_client.server_is_ready(),
        )
        if readiness != self.action_readiness:
            self.action_readiness = readiness
            print(
                f"ACTIONS|{int(readiness[0])}|{int(readiness[1])}",
                flush=True,
            )
        if all(readiness):
            self.nav2_ready = True
            self.startup_timer.cancel()
            print('NAV2_READY', flush=True)

    def lane_callback(self, msg):
        self.lane_total += 1
        if msg.valid:
            self.lane_valid_count += 1
        self.lane_last_valid = msg.valid

    def blockage_callback(self, msg):
        # Plan/rota basarisizligi olayi - hemen ayri satir olarak bildir (parent [WARN] basar).
        print(f"PLAN_FAIL|{msg.nav_error_code}|{msg.nav_error_msg}", flush=True)

    def print_stats(self):
        # Format monitored info for the parent process
        lane_pct = (100.0 * self.lane_valid_count / self.lane_total) if self.lane_total else 100.0
        print(
            f"MONITOR|{self.state}|{self.x:.3f}|{self.y:.3f}|{self.nav2_speed:.3f}"
            f"|{1 if self.lane_last_valid else 0}|{lane_pct:.0f}|{self.route_progress}",
            flush=True,
        )

def main():
    rclpy.init()
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
"""

def get_source_prefix():
    """Detects where setup files are and returns the bash source command prefix."""
    prefix = ""
    if os.path.exists("/opt/ros/jazzy/setup.bash"):
        prefix += "source /opt/ros/jazzy/setup.bash && "
    else:
        print("[WARNING] /opt/ros/jazzy/setup.bash not found. Sourcing system ROS defaults...")
    
    if os.path.exists("ros2_ws/install/setup.bash"):
        prefix += "source ros2_ws/install/setup.bash && "
    elif os.path.exists("install/setup.bash"):
        prefix += "source install/setup.bash && "
    else:
        raise HarnessError("Workspace install/setup.bash bulunamadı; önce colcon build çalıştırın.")
        
    return prefix


def _acquire_run_lock(path=LOCK_PATH):
    """Başka bir harness çalışmasının aynı ROS grafını sahiplenmesini engeller."""
    lock_directory = os.path.dirname(os.fspath(path))
    if lock_directory:
        os.makedirs(lock_directory, exist_ok=True)
    lock_file = open(path, "a+", encoding="utf-8")
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock_file.seek(0)
        owner_pid = lock_file.read().strip() or "bilinmiyor"
        lock_file.close()
        raise HarnessAlreadyRunning(
            f"Başka bir autonav_sim.py çalışıyor (PID: {owner_pid})."
        ) from exc

    lock_file.seek(0)
    lock_file.truncate()
    lock_file.write(str(os.getpid()))
    lock_file.flush()
    return lock_file


def _release_run_lock(lock_file):
    if lock_file is None:
        return
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
    finally:
        lock_file.close()


def _spawn_bash(command, *, env, **kwargs):
    """Alt süreçleri tek bir sinyal ile kapatılabilen ayrı oturumda başlatır."""
    return subprocess.Popen(
        ["bash", "-c", command],
        env=env,
        start_new_session=True,
        **kwargs,
    )


def _stop_process_group(name, process, timeout=5.0):
    if process is None:
        return

    process_group = process.pid
    print(f"[INFO] {name} süreç grubu sonlandırılıyor...")
    try:
        os.killpg(process_group, signal.SIGTERM)
    except ProcessLookupError:
        return
    except OSError as exc:
        print(f"[WARNING] {name} süreç grubuna SIGTERM gönderilemedi: {exc}")
        return

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        process.poll()
        try:
            os.killpg(process_group, 0)
        except ProcessLookupError:
            break
        time.sleep(0.1)
    else:
        print(f"[WARNING] {name} zamanında kapanmadı; SIGKILL gönderiliyor.")
        try:
            os.killpg(process_group, signal.SIGKILL)
        except ProcessLookupError:
            pass

    try:
        process.wait(timeout=1)
    except (subprocess.TimeoutExpired, ChildProcessError):
        pass


def cleanup(exit_code=0, reason=None):
    """Yalnızca bu harness'ın başlattığı süreç gruplarını sonlandırır."""
    global monitor_log, sim_log, auto_log, rviz_log, lane_debug_log
    global monitor_temp_path, run_lock, _cleanup_started

    if _cleanup_started:
        raise SystemExit(exit_code)
    _cleanup_started = True

    print("\n\n[INFO] Temizleme işlemi başlatılıyor...")

    for name, p in [("Monitor", monitor_process), ("Waypoint", waypoint_process), 
                    ("RViz", rviz_process), ("Lane Debug", lane_debug_process), ("Autonomy", autonomy_process), ("Gazebo Launch", gazebo_process)]:
        _stop_process_group(name, p)

    if monitor_temp_path and os.path.exists(monitor_temp_path):
        try:
            os.remove(monitor_temp_path)
        except OSError:
            pass
        monitor_temp_path = None

    for log_handle in (monitor_log, sim_log, auto_log, rviz_log, lane_debug_log):
        if log_handle is not None and not log_handle.closed:
            log_handle.close()
    monitor_log = sim_log = auto_log = rviz_log = lane_debug_log = None

    _release_run_lock(run_lock)
    run_lock = None

    if exit_code == 0:
        print(f"[SUCCESS] {reason or 'Test başarıyla tamamlandı.'}")
    else:
        print(f"[ERROR] {reason or 'Test başarısız oldu.'} (çıkış kodu: {exit_code})")
    raise SystemExit(exit_code)


def _handle_signal(sig, _frame):
    signal_name = signal.Signals(sig).name
    cleanup(128 + sig, f"{signal_name} sinyali alındı.")

def detect_gazebo_gpu():
    """Gazebo simülasyonunun hangi GPU'yu kullandığını tespit etmeye çalışır."""
    import glob
    pids = []
    
    # 1. Gazebo / ruby süreçlerinin PID'lerini bul
    for path in glob.glob("/proc/[0-9]*/cmdline"):
        try:
            with open(path, "rb") as f:
                cmdline = f.read().replace(b"\x00", b" ").decode("utf-8", errors="ignore")
                # Null byte replacement for cmdline parsing
                cmdline = cmdline.replace("\x00", " ")
                if "track.sdf" in cmdline or "gz sim" in cmdline or "gz-sim" in cmdline:
                    pid = path.split("/")[2]
                    pids.append(int(pid))
        except Exception:
            pass
            
    pids = list(set(pids))
    
    # 2. Gazebo logunda EGL/dri2 hatası var mı kontrol et (en kesin yazılımsal render kanıtı)
    try:
        if os.path.exists("log/autonav_sim_gazebo.log"):
            with open("log/autonav_sim_gazebo.log", "r") as f:
                log_content = f.read()
                if "failed to create dri2 screen" in log_content or "egl: failed to create dri2 screen" in log_content:
                    return "Yazılımsal CPU Render (HATA: EGL dri2 ekran oluşturamadı, log/autonav_sim_gazebo.log kontrol edin!)"
    except Exception:
        pass

    if not pids:
        return "Gazebo süreci bulunamadı (GPU tespiti yapılamadı)."

    # 3. nvidia-smi çıktısında bu PID'lerden biri var mı kontrol et
    try:
        res = subprocess.run(["nvidia-smi"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=2)
        if res.returncode == 0:
            for pid in pids:
                if str(pid) in res.stdout:
                    return f"Nvidia GPU (Nvidia-smi ile doğrulandı, PID: {pid})"
    except Exception:
        pass

    # 4. /proc/<pid>/maps dosyasını kontrol et (Nvidia, Intel veya Yazılımsal)
    for pid in pids:
        try:
            with open(f"/proc/{pid}/maps", "r", errors="ignore") as f:
                maps_content = f.read()
                if "nvidia" in maps_content:
                    return f"Nvidia GPU (Bellek haritalamasında Nvidia kitaplıkları aktif, PID: {pid})"
                elif "swrast" in maps_content or "llvmpipe" in maps_content:
                    return f"Yazılımsal CPU Render (LLVMpipe - Performans yavaş olabilir, PID: {pid})"
                elif "iris" in maps_content or "i915" in maps_content or "crocus" in maps_content:
                    return f"Intel Integrated GPU (Intel iGPU - Entegre Grafik, PID: {pid})"
                elif "dri/renderD128" in maps_content or "dri" in maps_content:
                    return f"Genel GPU/DRI Sürücüsü (PID: {pid})"
        except Exception:
            pass

    return "Tespit edilemedi (GPU veya CPU render durumu belirsiz)."

def _kill_stale_processes():
    """Kilit alındıktan sonra çökmüş eski koşuların sahipsiz süreçlerini temizler."""
    print("[INFO] Eski ROS/Gazebo kalıntıları temizleniyor...")
    patterns = [
        "gz sim", "parameter_bridge", "gazebo_cmd_bridge", "robot_state_publisher",
        "manual_mission_waypoints", "speed_pid_node", "drivetrain_node", "safety_node",
        "ekf_local_node", "ekf_global_node", "wheel_odometry_covariance", "nav2_",
        "controller_server", "planner_server", "bt_navigator", "behavior_server", "navsat_transform",
        # Sensörleri susan eski decision_node, sonraki koşuya sürekli acil duruş basabilir.
        "decision_node", "route_planner_node", "lane_detector_node",
        "robotaksi_autonav_monitor_", "tmp_monitor"
    ]
    for pattern in patterns:
        subprocess.run(["pkill", "-9", "-f", pattern], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)


_CLOCK_SAMPLE_PATTERN = re.compile(
    r"sec:\s*(-?\d+)\s*\n\s*nanosec:\s*(\d+)",
    re.MULTILINE,
)
_ANSI_ESCAPE_PATTERN = re.compile(r"\x1b\[[0-9;]*m")
_LIFECYCLE_MILESTONE_PATTERN = re.compile(
    r"\b(Configuring|Activating) ([A-Za-z0-9_]+)")


def _parse_clock_samples(output):
    return [
        int(sec) * 1_000_000_000 + int(nanosec)
        for sec, nanosec in _CLOCK_SAMPLE_PATTERN.findall(output)
    ]


def _clock_samples_are_healthy(samples, minimum_samples=3):
    """Tekrarlanan örnekleri kabul eder, geriye sıçramayı ve durmuş saati reddeder."""
    return (
        len(samples) >= minimum_samples
        and all(current >= previous for previous, current in zip(samples, samples[1:]))
        and samples[-1] > samples[0]
    )


def _new_startup_status():
    return {
        "probe_ready": False,
        "clock_ready": False,
        "odom_ready": False,
        "nav2_ready": False,
        "clock_error": None,
        "lifecycle": {},
        "actions": (False, False),
    }


def _consume_monitor_line(status, line):
    """Kalıcı monitörün başlangıç olaylarını tek bir DDS katılımcısından toplar."""
    event = line.strip()
    if event == "PROBE_READY":
        status["probe_ready"] = True
    elif event.startswith("CLOCK_READY|"):
        status["clock_ready"] = True
    elif event == "ODOM_READY":
        status["odom_ready"] = True
    elif event == "NAV2_READY":
        status["nav2_ready"] = True
    elif event.startswith("CLOCK_ERROR|"):
        try:
            _, previous_ns, current_ns = event.split("|", 2)
            status["clock_error"] = (int(previous_ns), int(current_ns))
        except ValueError:
            status["clock_error"] = (0, 0)
    elif event.startswith("LIFECYCLE|"):
        try:
            _, node_name, state_id, label = event.split("|", 3)
            status["lifecycle"][node_name] = (int(state_id), label)
        except ValueError:
            pass
    elif event.startswith("ACTIONS|"):
        try:
            _, navigate_to_pose, navigate_through_poses = event.split("|", 2)
            status["actions"] = (
                navigate_to_pose == "1",
                navigate_through_poses == "1",
            )
        except ValueError:
            pass
    return event


def _clock_error_message(previous_ns, current_ns):
    backward_seconds = max(0, previous_ns - current_ns) / 1_000_000_000
    return (
        f"/clock {backward_seconds:.3f} saniye geriye sıçradı; "
        "ROS-Gazebo saat köprüsü kararsız."
    )


def _nav2_log_diagnostic(log_path):
    """Log selinde kaybolan son lifecycle adımını ve taşıma belirtilerini özetler."""
    last_milestone = None
    last_controller_marker = None
    shared_memory_errors = 0
    clock_jumps = 0
    try:
        with open(log_path, "r", encoding="utf-8", errors="replace") as log_file:
            for line in log_file:
                clean_line = _ANSI_ESCAPE_PATTERN.sub("", line)
                if "Failed init_port" in clean_line:
                    shared_memory_errors += 1
                if "Detected jump back in time" in clean_line:
                    clock_jumps += 1
                if "lifecycle_manager" in clean_line:
                    milestone = _LIFECYCLE_MILESTONE_PATTERN.search(clean_line)
                    if milestone:
                        last_milestone = f"{milestone.group(1)} {milestone.group(2)}"
                controller_marker = re.search(
                    r"Controller Server has .* controllers available\.", clean_line)
                if controller_marker:
                    last_controller_marker = controller_marker.group(0)
    except OSError:
        return f"{log_path} okunamadı"

    details = [f"son lifecycle adımı={last_milestone or 'görülmedi'}"]
    if last_controller_marker:
        details.append(f"controller_server={last_controller_marker}")
    if shared_memory_errors:
        details.append(f"FastDDS SHM hatası={shared_memory_errors}")
    if clock_jumps:
        details.append(f"geriye saat sıçraması={clock_jumps}")
    return "; ".join(details)


def _startup_status_diagnostic(status, log_path):
    state_id, state_label = status["lifecycle"].get(
        "bt_navigator", (-1, "service_unavailable"))
    navigate_to_pose, navigate_through_poses = status["actions"]
    return (
        f"bt_navigator={state_label} [{state_id}], "
        f"navigate_to_pose={'hazır' if navigate_to_pose else 'değil'}, "
        f"navigate_through_poses={'hazır' if navigate_through_poses else 'değil'}; "
        f"{_nav2_log_diagnostic(log_path)}"
    )


def _wait_for_startup_flag(
    status,
    flag,
    deadline,
    monitor,
    monitor_log_path,
    watched_processes=(),
):
    """Alt süreç sessiz kalsa bile verilen duvar-saati son tarihini aşmaz."""
    while True:
        if status["clock_error"] is not None:
            return False, _clock_error_message(*status["clock_error"])
        if status[flag]:
            return True, None

        monitor_error = _exited_process_diagnostic(
            monitor, "Süreç izleme düğümü", monitor_log_path)
        if monitor_error is not None:
            return False, monitor_error
        for process, name, log_path in watched_processes:
            process_error = _exited_process_diagnostic(process, name, log_path)
            if process_error is not None:
                return False, process_error

        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False, "Başlangıç için ayrılan duvar-saati süresi doldu."

        try:
            readable, _, _ = select.select(
                [monitor.stdout], [], [], min(0.5, remaining))
        except (OSError, ValueError) as exc:
            return False, f"Süreç izleme çıkışı okunamadı: {exc}"
        if not readable:
            continue

        line = monitor.stdout.readline()
        if not line:
            return False, _exited_process_diagnostic(
                monitor, "Süreç izleme düğümü", monitor_log_path
            ) or "Süreç izleme düğümünün çıktı kanalı kapandı."
        _consume_monitor_line(status, line)


def _read_log_tail(log_path, max_lines=20):
    """Erken süreç hatasında terminali taşırmadan logun son bölümünü döndürür."""
    try:
        with open(log_path, "r", encoding="utf-8", errors="replace") as log_file:
            return "".join(deque(log_file, maxlen=max_lines)).rstrip()
    except OSError:
        return ""


def _exited_process_diagnostic(process, name, log_path):
    return_code = process.poll()
    if return_code is None:
        return None

    diagnostic = f"{name} beklenmedik biçimde kapandı (kod={return_code})."
    log_tail = _read_log_tail(log_path)
    if log_tail:
        indented_tail = "\n".join(f"        {line}" for line in log_tail.splitlines())
        diagnostic += f"\n        {log_path} son satırları:\n{indented_tail}"
    else:
        diagnostic += f" Ayrıntı için {log_path} dosyasını kontrol edin."
    return diagnostic


def _topic_publisher_count(prefix, env, topic_name):
    try:
        result = subprocess.run(
            ["bash", "-c", f"{prefix} ros2 topic info {topic_name} --no-daemon"],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            timeout=5,
            text=True,
        )
        if "Publisher count:" not in result.stdout:
            return 0
        return int(result.stdout.split("Publisher count:")[1].split()[0])
    except (subprocess.TimeoutExpired, ValueError, IndexError):
        return None


def _probe_clock(prefix, env, duration_seconds=4):
    command = (
        f"{prefix} timeout {duration_seconds} ros2 topic echo /clock "
        "--field clock --qos-reliability best_effort --no-daemon"
    )
    try:
        result = subprocess.run(
            ["bash", "-c", command],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=duration_seconds + 3,
            text=True,
        )
    except subprocess.TimeoutExpired:
        return False, []

    samples = _parse_clock_samples(result.stdout)
    return _clock_samples_are_healthy(samples), samples


def _wait_for_sim_clock(prefix, env, process, log_path, attempts=60, retry_delay=2.0):
    """Tekil /clock'u bekler; launch ölürse DDS zaman aşımını beklemeden döner."""
    clock_error = None
    for _ in range(attempts):
        launch_error = _exited_process_diagnostic(process, "Gazebo launch", log_path)
        if launch_error is not None:
            return None, launch_error, True

        count = _topic_publisher_count(prefix, env, "/clock")
        if count is not None and count > 1:
            # SIGKILL sonrasında DDS uç noktası kira süresi boyunca grafikte kalabilir.
            clock_error = (
                f"/clock için hâlâ {count} yayıncı görünüyor; DDS temizliği bekleniyor.")
        if count == 1:
            healthy, samples = _probe_clock(prefix, env)
            if healthy:
                return samples, None, False
            clock_error = "/clock mesajları ilerlemiyor veya geriye sıçrıyor."

        # Launch, DDS sorgusunda kapanmış olabilir; iki saniyelik beklemeye girmeden bildir.
        launch_error = _exited_process_diagnostic(process, "Gazebo launch", log_path)
        if launch_error is not None:
            return None, launch_error, True
        time.sleep(retry_delay)

    return None, clock_error or "Simülasyon saati (/clock) başlatılamadı.", False


def main():
    global gazebo_process, autonomy_process, waypoint_process, monitor_process
    global monitor_log, rviz_process, lane_debug_process, sim_log, auto_log
    global rviz_log, lane_debug_log, monitor_temp_path, run_lock

    # Auto-detect if a display server is present
    has_display = "DISPLAY" in os.environ and os.environ["DISPLAY"].strip() != ""
    default_headless = not has_display

    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description=(
            "Robotaksi sim test harness'ı: tek komutla uçtan uca otonom sürüş koşusu yapar.\n"
            "Aynı anda yalnızca bir koşuya izin verir. Sırasıyla (1) çökmüş eski koşulardan\n"
            "kalan ROS/Gazebo süreçlerini temizler, (2) Gazebo'yu\n"
            "başlatır (rt_sim sim.launch.py), (3) tam otonomi yığınını kaldırır (rt_bringup\n"
            "nav2_autonomy.launch.py: EKF + Nav2 + algılama + karar + güvenlik), (4) hedef(ler)i\n"
            "gönderir ve durum makinesini canlı izler.\n"
            "\n"
            "Koordinatlar METRE'dir: static profilinde map, mapless profilinde başlangıçtaki\n"
            "yerel odom çerçevesi kullanılır. Araç (0,0)'da, +x yönüne bakarak spawn olur.\n"
            "Pist yerleşimi için: rt_sim/worlds/generate_track.py.\n"
            "\n"
            "Çıkış koşulları: durum FINISH olunca '[SUCCESS] Araç hedeflenen koordinata\n"
            "başarıyla ulaştı!' basar ve 0 ile çıkar; EMERGENCY, zaman aşımı veya başlatma\n"
            "hatasında sıfırdan farklı kod döndürür. Alt süreç logları: log/autonav_sim_gazebo.log ve\n"
            "log/autonav_sim_autonomy.log (controller_server dahil tüm yığın)."
        ),
        epilog=(
            "Örnekler:\n"
            "  %(prog)s -x 20 --headless          # (20, 0) hedefine sürüş, GUI'siz\n"
            "  %(prog)s -w '15,0 35,10'           # iki duraklı rota (sırayla tüketilir)\n"
            "  %(prog)s --navigation-mode mapless -x 20  # haritasız rolling-costmap profili\n"
            "  %(prog)s --rviz --lane-debug       # GUI + Nav2/şerit teşhis pencereleri\n"
            "  %(prog)s --world track_perimeter.sdf -x 20   # iç duvarsız pist provası\n"
            "\n"
            "Durum satırını dosyaya alıp incelemek için: ... > kosu.log; tr '\\r' '\\n' < kosu.log"
        ))
    parser.add_argument("-x", type=float, default=10.0,
                        help="Hedef X koordinatı, static=map/mapless=odom, metre "
                             "(varsayılan: %(default)s). "
                             "-w verilirse yok sayılır.")
    parser.add_argument("-y", type=float, default=0.0,
                        help="Hedef Y koordinatı, static=map/mapless=odom, metre "
                             "(varsayılan: %(default)s). "
                             "-w verilirse yok sayılır.")
    parser.add_argument("-w", "--waypoints", type=str, default=None, metavar="'X1,Y1 X2,Y2 ...'",
                        help="Çok duraklı rota; çiftler boşluk veya ';' ile ayrılır (örn. -w '15,0 35,10'). "
                             "decision_node listeyi sırayla tüketir: her hedefe varış diğerini tetikler, "
                             "sonuncuya varınca FINISH. Verilirse -x/-y yok sayılır.")
    parser.add_argument("--headless", action="store_true", default=default_headless,
                        help="Gazebo'yu GUI penceresi olmadan çalıştır (fizik+sensör render aynen çalışır; "
                             "CI/SSH için). Varsayılan: DISPLAY yoksa otomatik açık (şu an: %(default)s).")
    parser.add_argument("--no-headless", action="store_false", dest="headless",
                        help="Gazebo GUI'sini zorla aç (DISPLAY tespit edilse de edilmese de).")
    parser.add_argument("--rviz", action="store_true",
                        help="RViz'i Nav2 teşhis profiliyle aç (rt_bringup/config/robotaksi_debug.rviz: "
                             "global plan, MPPI yörüngesi, local/global costmap). DISPLAY gerektirir.")
    parser.add_argument("--lane-debug", action="store_true",
                        help="rqt_image_view ile şerit algılama ara çıktısını aç (/perception/lane_debug: "
                             "kuşbakışı görüntü + bant tespit işaretleri). Abone olunması çizimi başlatır "
                             "(headless koşuda bu konu boş kalır). DISPLAY gerektirir.")
    nav2_source_group = parser.add_mutually_exclusive_group()
    nav2_source_group.add_argument(
        "--nav2-only", action="store_true", dest="nav2_only", default=False,
        help="Karar katmanının direct_override/speed_limit girdilerini yalnız tanılama amacıyla "
             "devre dışı bırak; safety_node yetkisi değişmez.")
    nav2_source_group.add_argument(
        "--no-nav2-only", action="store_false", dest="nav2_only",
        help=argparse.SUPPRESS)
    parser.add_argument(
        "--navigation-mode",
        choices=("static", "mapless"),
        default="static",
        help="Nav2 profili: static sabit pist haritası+grafı, mapless lidar-only rolling "
             "costmap+doğrudan sıralı waypoint (varsayılan: %(default)s).",
    )
    parser.add_argument("--world", type=str, default=None, metavar="DOSYA.sdf",
                        help="rt_sim/worlds/ altındaki dünya dosyası (varsayılan: track.sdf = tüm "
                             "bariyerli tam pist). Alternatifler: track_perimeter.sdf (iç duvarlar yok, "
                             "yalnız dış çevre+durak cepleri+tünel — gerçek pist provası, "
                             "STATIK_HARITA_PLANI.md SS4). static profilinde harita aynı kalır; "
                             "mapless profilinde map_server kullanılmaz.")
    parser.add_argument(
        "--mission-timeout-sec",
        type=float,
        default=600.0,
        metavar="SANIYE",
        help="Görev başladıktan sonraki azami bekleme süresi; 0 devre dışı bırakır "
             "(varsayılan: %(default)s).",
    )
    parser.add_argument(
        "--startup-timeout-sec",
        type=float,
        default=60.0,
        metavar="SANIYE",
        help="Otonomi launch'ından EKF ve Nav2 hazır olana kadarki toplam duvar-saati "
             "sınırı (varsayılan: %(default)s).",
    )
    args = parser.parse_args()

    # Gorev hedef listesi: -w verilirse coklu, yoksa tek (-x/-y) hedef.
    # decision_node zaten /mission/waypoints listesini mission_index ile sirayla tuketiyor;
    # burasi sadece listeyi manual_mission_waypoints'e gecirir + ekranda ilerlemeyi izler.
    if args.waypoints:
        try:
            waypoints = []
            for tok in args.waypoints.replace(";", " ").split():
                xs, ys = tok.split(",")
                waypoints.append((float(xs), float(ys)))
        except ValueError:
            parser.error(f"--waypoints ayrıştırılamadı: '{args.waypoints}' (beklenen biçim: 'x1,y1 x2,y2 ...')")
        if not waypoints:
            parser.error("--waypoints en az bir 'x,y' çifti içermeli")
    else:
        waypoints = [(args.x, args.y)]

    if args.mission_timeout_sec < 0:
        parser.error("--mission-timeout-sec negatif olamaz")
    if args.startup_timeout_sec <= 0:
        parser.error("--startup-timeout-sec sıfırdan büyük olmalı")

    try:
        run_lock = _acquire_run_lock()
    except HarnessAlreadyRunning as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        raise SystemExit(2) from exc

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    # Geniş kalıntı temizliği yalnızca tek-koşu kilidi elde edildikten sonra güvenlidir.
    _kill_stale_processes()

    print(BANNER)
    print("[HEDEF] Rota: " + " -> ".join(f"({x:.2f}, {y:.2f})" for x, y in waypoints)
          + (f"  [{len(waypoints)} waypoint]" if len(waypoints) > 1 else ""))
    print(f"[MOD] Headless: {args.headless} (DISPLAY tespit edilmediyse varsayılan olarak True'dur)")
    print(f"[MOD] nav2_only: {args.nav2_only}")
    print(f"[MOD] navigation_mode: {args.navigation_mode}")
    if args.world:
        print(f"[MOD] Dünya: {args.world}")
    
    # Create logs directory if it doesn't exist
    os.makedirs("log", exist_ok=True)
    
    # Benzersiz dosya adı, çöken eski koşunun yeni monitör kodunu ezmesini engeller.
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        prefix="robotaksi_autonav_monitor_",
        suffix=".py",
        dir="/tmp",
        delete=False,
    ) as monitor_file:
        monitor_file.write(MONITOR_CODE)
        monitor_temp_path = monitor_file.name
        
    prefix = get_source_prefix()
    
    # Set ROS_DOMAIN_ID=71 and NVIDIA GPU acceleration environment variables
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = "71"
    odometry_topic = (
        "/odometry/local" if args.navigation_mode == "mapless" else "/odometry/filtered")
    mission_frame = "odom" if args.navigation_mode == "mapless" else "map"
    env["ROBOTAKSI_ODOMETRY_TOPIC"] = odometry_topic
    decision_config = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "ros2_ws", "src", "rt_bringup", "config", "decision.yaml",
    )
    env["ROBOTAKSI_MISSION_FRONT_OFFSET_M"] = str(_read_float_parameter(
        decision_config, "mission_goal_front_offset_m"))
    env["__NV_PRIME_RENDER_OFFLOAD"] = "1"
    env["__GLX_VENDOR_LIBRARY_NAME"] = "nvidia"
    # Alt süreçlerin stdout'u tty değil dosya olduğundan blok-tamponlanır; koşu elle
    # kapatıldığında son dakikaların logu (örn. Nav2 action sonucu) diske hiç düşmüyordu.
    # Python düğümleri/launch için satırbaşı flush, rcutils (C++ düğüm logları) için
    # tamponsuz akış zorlanır.
    env["PYTHONUNBUFFERED"] = "1"
    env["RCUTILS_LOGGING_BUFFERED_STREAM"] = "0"

    # Eski sürüm veya başka makinedeki harness repo kilidini kullanmayabilir; mevcut saat
    # yayıncısını yeni simi başlatmadan reddetmek iki zaman çizelgesinin karışmasını önler.
    print("      [PREFLIGHT] ROS grafında başka /clock yayıncısı olmadığı doğrulanıyor...")
    graph_clear = False
    existing_clock_publishers = None
    for _ in range(15):
        existing_clock_publishers = _topic_publisher_count(prefix, env, "/clock")
        if existing_clock_publishers == 0:
            graph_clear = True
            break
        time.sleep(2.0)
    if not graph_clear:
        cleanup(
            2,
            f"ROS domain 71 üzerinde başka bir /clock yayıncısı aktif "
            f"(sayı={existing_clock_publishers if existing_clock_publishers is not None else 'bilinmiyor'}).",
        )
    
    # 1. Start Simulation
    headless_val = "true" if args.headless else "false"
    world_launch_arg = f" world:={args.world}" if args.world else ""
    print(f"[1/5] Gazebo Simülasyonu başlatılıyor (rt_sim sim.launch.py headless:={headless_val}{world_launch_arg})...")
    sim_log = open("log/autonav_sim_gazebo.log", "w")
    gazebo_process = _spawn_bash(
        f"{prefix} ros2 launch rt_sim sim.launch.py headless:={headless_val}{world_launch_arg}",
        env=env,
        stdout=sim_log,
        stderr=sim_log
    )
    
    # Yalnız yayıncı sayısı yeterli değildir; geriye sıçrayan saat TF/Nav2'yi bozar.
    print("      [WAIT] Simülasyon saati (/clock) bekleniyor...")
    samples, clock_error, launch_exited = _wait_for_sim_clock(
        prefix, env, gazebo_process, sim_log.name)
    if samples is None:
        print(f"[ERROR] {clock_error}")
        if not launch_exited:
            print("        Gazebo grafik/EGL hatası almış olabilir.")
            print(
                "        Eğer grafik hatası varsa, script'i '--headless' parametresi ile "
                "çalıştırın:")
            print("        ./autonav_sim.py --headless")
        failure_reason = (
            "Gazebo launch, /clock başlamadan kapandı."
            if launch_exited
            else "Sağlıklı ve tekil bir simülasyon saati doğrulanamadı."
        )
        cleanup(1, failure_reason)

    elapsed = (samples[-1] - samples[0]) / 1_000_000_000
    print(f"      [OK] Simülasyon saati tek yayıncıyla ilerliyor ({elapsed:.2f} s örneklendi).")
        
    # GPU Tespiti yap
    print("      [GPU] Gazebo ekran kartı kullanımı kontrol ediliyor...")
    gpu_status = detect_gazebo_gpu()
    print(f"      [GPU] Tespit Edilen Grafik Birimi: {gpu_status}")

    # Tek kalıcı katılımcı, otonomi başlarken hem saati hem gerçek veri/action hazır oluşunu
    # izler. Her sorguda yeni ros2cli katılımcısı açmak DDS keşif fırtınası oluşturur.
    print("      [MONITOR] Kalıcı ROS başlangıç denetimi bağlanıyor...")
    monitor_log = open("log/autonav_sim_monitor.log", "w")
    monitor_process = _spawn_bash(
        f"{prefix} python3 {monitor_temp_path}",
        env=env,
        stdout=subprocess.PIPE,
        stderr=monitor_log,
        text=True,
    )
    startup_status = _new_startup_status()
    monitor_deadline = time.monotonic() + args.startup_timeout_sec
    monitor_watch = ((gazebo_process, "Gazebo launch", sim_log.name),)
    for readiness_flag in ("probe_ready", "clock_ready"):
        ready, startup_error = _wait_for_startup_flag(
            startup_status,
            readiness_flag,
            monitor_deadline,
            monitor_process,
            monitor_log.name,
            monitor_watch,
        )
        if not ready:
            print(f"[ERROR] Kalıcı başlangıç denetimi hazırlanamadı: {startup_error}")
            cleanup(1, "Kalıcı ROS başlangıç denetimi hazırlanamadı.")
    print("      [OK] Kalıcı denetim /clock akışına bağlandı.")
    
    # 2. Start Autonomy
    nav2_only_val = "true" if args.nav2_only else "false"
    print(
        "[2/5] Otonomi yığını başlatılıyor "
        f"(nav2_only:={nav2_only_val}, navigation_mode:={args.navigation_mode})...")
    auto_log = open("log/autonav_sim_autonomy.log", "w")
    autonomy_process = _spawn_bash(
        f"{prefix} ros2 launch rt_bringup nav2_autonomy.launch.py "
        f"nav2_only:={nav2_only_val} navigation_mode:={args.navigation_mode}",
        env=env,
        stdout=auto_log,
        stderr=auto_log
    )
    autonomy_started = time.monotonic()
    startup_deadline = autonomy_started + args.startup_timeout_sec
    autonomy_watch = (
        (gazebo_process, "Gazebo launch", sim_log.name),
        (autonomy_process, "Otonomi launch", auto_log.name),
    )
    
    # 3. Yayıncı adını görmek yerine ilk gerçek odometri örneğini bekle.
    print("[3/5] EKF Filtreleme (localization) bekleniyor...")
    ekf_ready, startup_error = _wait_for_startup_flag(
        startup_status,
        "odom_ready",
        startup_deadline,
        monitor_process,
        monitor_log.name,
        autonomy_watch,
    )
    if not ekf_ready:
        print(f"[ERROR] EKF başlatılamadı: {startup_error}")
        cleanup(1, "EKF başlatılamadı.")
    print("      [OK] EKF aktif ve gerçek konum verisi yayınlanıyor.")
        
    # 4. Aynı katılımcı bt_navigator durumunu izler; action istemcileri yalnız lifecycle aktif
    # olduktan sonra oluşturulur. Böylece controller_server configure sırasında DDS yükü artmaz.
    print("[4/5] Nav2 lifecycle aktivasyonu ve action sunucuları bekleniyor...")
    nav2_ready, startup_error = _wait_for_startup_flag(
        startup_status,
        "nav2_ready",
        startup_deadline,
        monitor_process,
        monitor_log.name,
        autonomy_watch,
    )
    if not nav2_ready:
        print(f"[ERROR] Nav2 lifecycle aktivasyonu tamamlanamadı: {startup_error}")
        print(f"        {_startup_status_diagnostic(startup_status, auto_log.name)}")
        cleanup(1, "Nav2 lifecycle aktivasyonu tamamlanamadı.")
    startup_elapsed = time.monotonic() - autonomy_started
    print(
        f"      [OK] Nav2 aktif; iki action sunucusu da hazır "
        f"({startup_elapsed:.1f} s toplam başlangıç).")
        
    # 4.5. (Istege bagli) RViz teshis gorunumu - yesil: DUBIN global plani, mavi: MPPI'nin
    # sectigi yorunge (/trajectories, nav2_params'ta visualize: true gerektirir), costmap + scan.
    if args.rviz:
        if not has_display:
            print("[WARN] --rviz istendi ama DISPLAY yok - RViz atlaniyor.")
        else:
            print("[4.5/5] RViz teshis gorunumu baslatiliyor...")
            rviz_cfg = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "ros2_ws", "src", "rt_bringup", "config", "robotaksi_debug.rviz")
            rviz_log = open("log/autonav_sim_rviz.log", "w")
            rviz_process = _spawn_bash(
                f"{prefix} rviz2 -d {rviz_cfg} --ros-args -p use_sim_time:=true",
                env=env, stdout=rviz_log, stderr=rviz_log
            )

    if args.lane_debug:
        if not has_display:
            print("[WARN] --lane-debug istendi ama DISPLAY yok - rqt_image_view atlaniyor.")
        else:
            print("[4.6/5] Serit takip hata ayiklama gorunumu baslatiliyor...")
            lane_debug_log = open("log/autonav_sim_lane_debug.log", "w")
            lane_debug_process = _spawn_bash(
                f"{prefix} ros2 run rqt_image_view rqt_image_view /perception/lane_debug",
                env=env, stdout=lane_debug_log, stderr=lane_debug_log
            )

    # 5. Aynı monitör görev boyunca saat/FSM/konum sağlığını izlemeyi sürdürür.
    print("[5/5] Süreç izleme düğümü hazır.")
    
    # Send waypoints
    wx_list = "[" + ", ".join(f"{x}" for x, _ in waypoints) + "]"
    wy_list = "[" + ", ".join(f"{y}" for _, y in waypoints) + "]"
    print(f"\n[MISSION] {len(waypoints)} hedefli rota gönderiliyor: "
          + " -> ".join(f"({x:.2f}, {y:.2f})" for x, y in waypoints))
    waypoint_cmd = (
        f"{prefix} ros2 run rt_localization manual_mission_waypoints.py --ros-args "
        f"-p waypoints_x:='{wx_list}' -p waypoints_y:='{wy_list}' "
        f"-p frame_id:={mission_frame}")
    waypoint_process = _spawn_bash(
        waypoint_cmd,
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL
    )
    
    # Spin and monitor output
    print("\n--------------------------- DURUM RAPORU ---------------------------")
    print("Kapatmak için CTRL+C tuşlarına basın.\n")
    
    last_state = "UNKNOWN"
    # Gösterim, şeride izdüşürülen rota pozu yerine decision_node'un tamamladığı ham görev
    # noktalarını izler; konum da şartnamedeki görev referansıyla aynı biçimde araç ön ucudur.
    wp_idx = 0
    WP_DISPLAY_TOL = 2.0
    plan_fail_count = 0   # PLAN_FAIL olaylari (RouteBlockage / Nav2 hedef reddi) sayaci
    mission_started = time.monotonic()
    exit_code = 1
    exit_reason = "Görev tamamlanmadan izleme döngüsü sona erdi."
    try:
        while True:
            if (
                args.mission_timeout_sec > 0
                and time.monotonic() - mission_started > args.mission_timeout_sec
            ):
                exit_reason = f"Görev {args.mission_timeout_sec:.1f} saniyede tamamlanamadı."
                print(f"\n[ERROR] {exit_reason}")
                break

            line = monitor_process.stdout.readline()
            if not line:
                exit_reason = (
                    f"Süreç izleme düğümü kapandı (kod={monitor_process.poll()}); "
                    "log/autonav_sim_monitor.log dosyasını kontrol edin."
                )
                print(f"\n[ERROR] {exit_reason}")
                break

            if line.startswith("CLOCK_ERROR|"):
                _, previous_ns, current_ns = line.strip().split("|", 2)
                exit_reason = _clock_error_message(
                    int(previous_ns), int(current_ns))
                print(f"\n[ERROR] {exit_reason}")
                break

            if line.startswith("PLAN_FAIL|"):
                _, err_code, err_msg = line.strip().split("|", 2)
                plan_fail_count += 1
                detail = f" ({err_msg})" if err_msg else ""
                sys.stdout.write(
                    f"\n[WARN] \033[1;33mPlan hatası #{plan_fail_count}\033[0m: "
                    f"Nav2 hedefi reddedildi (kod={err_code}){detail}\n"
                )
                sys.stdout.flush()
                continue

            if line.startswith("MONITOR|"):
                parts = line.strip().split("|")
                if len(parts) >= 4:
                    state = parts[1]
                    cx = float(parts[2])
                    cy = float(parts[3])
                    nav2_speed = float(parts[4]) if len(parts) >= 5 else 0.0
                    lane_valid = parts[5] == "1" if len(parts) >= 6 else True
                    lane_pct = float(parts[6]) if len(parts) >= 7 else 100.0

                    if len(parts) >= 8:
                        route_progress = max(0, int(parts[7]))
                        wp_idx = max(
                            wp_idx,
                            min(route_progress, len(waypoints) - 1),
                        )

                    tx, ty = waypoints[wp_idx]
                    dist = ((tx - cx)**2 + (ty - cy)**2)**0.5
                    if (
                        len(parts) < 8
                        and dist < WP_DISPLAY_TOL
                        and wp_idx < len(waypoints) - 1
                    ):
                        sys.stdout.write(
                            f"\n[INFO] Ara hedef {wp_idx + 1}/{len(waypoints)} ({tx:.2f}, {ty:.2f}) geçildi.\n"
                        )
                        sys.stdout.flush()
                        wp_idx += 1
                        tx, ty = waypoints[wp_idx]
                        dist = ((tx - cx)**2 + (ty - cy)**2)**0.5

                    wp_tag = f" | Hedef: {wp_idx + 1}/{len(waypoints)}" if len(waypoints) > 1 else ""
                    # Serit-takibi rozeti: anlik gecerlilik + kosu boyu gecerli-kare orani.
                    lane_color = "1;32" if lane_valid else "1;31"
                    lane_tag = f" | Şerit: \033[{lane_color}m{'OK' if lane_valid else 'GEÇERSİZ'} {lane_pct:.0f}%\033[0m"
                    fail_tag = f" | \033[1;31mPlanHata: {plan_fail_count}\033[0m" if plan_fail_count else ""
                    # Print beautifully
                    sys.stdout.write(
                        f"\r\033[K[STATUS] Durum: \033[1;36m{state:<20}\033[0m | Ön Uç: X={cx:>6.2f}m, Y={cy:>6.2f}m | Mesafe: \033[1;32m{dist:.2f}m\033[0m{wp_tag} | Nav2 Speed: \033[1;35m{nav2_speed:.2f} m/s\033[0m{lane_tag}{fail_tag}"
                    )
                    sys.stdout.flush()
                    
                    if state != last_state:
                        # Log state transitions
                        sys.stdout.write(f"\n[INFO] Durum Değişikliği: {last_state} -> \033[1;33m{state}\033[0m\n")
                        sys.stdout.flush()
                        last_state = state
                        
                    if state == "FINISH":
                        print("\n\n[SUCCESS] Araç hedeflenen koordinata başarıyla ulaştı!")
                        exit_code = 0
                        exit_reason = "Araç hedeflenen koordinata başarıyla ulaştı."
                        break
                        
                    if state == "EMERGENCY":
                        print("\n\n[WARNING] Sistem Acil Durum (EMERGENCY) durumuna girdi!")
                        exit_reason = "Sistem EMERGENCY durumuna girdi."
                        break
                        
            time.sleep(0.05)
    except KeyboardInterrupt:
        exit_code = 130
        exit_reason = "Kullanıcı koşuyu durdurdu."
    except Exception as exc:
        traceback.print_exc()
        exit_reason = f"İzleme döngüsü beklenmeyen hatayla durdu: {exc}"
    finally:
        cleanup(exit_code, exit_reason)

if __name__ == '__main__':
    try:
        main()
    except SystemExit:
        raise
    except Exception as exc:
        traceback.print_exc()
        if run_lock is not None:
            cleanup(1, f"Harness beklenmeyen hatayla durdu: {exc}")
        raise SystemExit(1) from exc
