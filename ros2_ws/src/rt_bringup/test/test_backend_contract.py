"""test_backend_contract.py: sim/gerçek backend ortak topic sözleşmesini (docs/
GERCEK_DONANIM_ENTEGRASYON_PLANI.md §2.2 ve §M1.2) statik olarak kilitler. ROS çalışma zamanı
gerektirmez; kaynak/launch/YAML dosyalarını metin/AST düzeyinde denetler.

M1 commit'inde bazı testler KASITLI olarak kırmızıdır (henüz var olmayan M2/M5/M6/M7 dosya ve
davranışlarına bağlıdır) — xfail/skip YOK, ilgili kilometre taşı ilerledikçe yeşile döner
(plan §5/M1.2).
"""
from __future__ import annotations

import ast
import re
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[4]
RT_BRINGUP = REPO_ROOT / "ros2_ws" / "src" / "rt_bringup"
RT_SIM = REPO_ROOT / "ros2_ws" / "src" / "rt_sim"
RT_SAFETY = REPO_ROOT / "ros2_ws" / "src" / "rt_safety"
RT_CONTROL = REPO_ROOT / "ros2_ws" / "src" / "rt_control"
RT_HW_INTERFACE = REPO_ROOT / "ros2_ws" / "src" / "rt_hw_interface"
RT_DESCRIPTION = REPO_ROOT / "ros2_ws" / "src" / "rt_description"
RT_LOCALIZATION = REPO_ROOT / "ros2_ws" / "src" / "rt_localization"
RT_PERCEPTION = REPO_ROOT / "ros2_ws" / "src" / "rt_perception"
RT_PLANNING = REPO_ROOT / "ros2_ws" / "src" / "rt_planning"
RT_DECISION = REPO_ROOT / "ros2_ws" / "src" / "rt_decision"
RT_MSGS = REPO_ROOT / "ros2_ws" / "src" / "rt_msgs"

# Production graf: gerçek/sim backend'de fiilen çalışan launch dosyaları.
# test_video.launch.py ve rt_description/launch/rsp.launch.py KASITLI DIŞARIDA -
# AGENTS.md ve plan §6.1 (M2.1) bunları legacy/kullanılmayan olarak işaretliyor.
PRODUCTION_LAUNCH_FILES = [
    RT_BRINGUP / "launch" / "nav2_autonomy.launch.py",
    RT_BRINGUP / "launch" / "sensors.launch.py",
    RT_SIM / "launch" / "sim.launch.py",
    RT_LOCALIZATION / "launch" / "dual_ekf_navsat.launch.py",
    RT_DESCRIPTION / "launch" / "description.launch.py",
]

# (paket, executable) -> bu repodaki kaynak dosyası. Yalnızca rt_* paketleri; Nav2/
# robot_localization gibi üçüncü taraf executable'lar rt_msgs'e bağımlı değildir ve buradan
# denetlenmez.
_RT_EXECUTABLE_SOURCES = {
    ("rt_safety", "safety_node"): RT_SAFETY / "src" / "safety_node.cpp",
    ("rt_hw_interface", "hw_gpio_node.py"): RT_HW_INTERFACE / "scripts" / "hw_gpio_node.py",
    ("rt_control", "drivetrain_node.py"): RT_CONTROL / "scripts" / "drivetrain_node.py",
    ("rt_control", "speed_pid_node.py"): RT_CONTROL / "scripts" / "speed_pid_node.py",
    ("rt_control", "nav2_translation_node.py"): RT_CONTROL / "scripts" / "nav2_translation_node.py",
    ("rt_control", "keyboard_layer_node.py"): RT_CONTROL / "scripts" / "keyboard_layer_node.py",
    ("rt_control", "pure_pursuit_node.py"): RT_CONTROL / "scripts" / "pure_pursuit_node.py",
    ("rt_sim", "gazebo_cmd_bridge.py"): RT_SIM / "scripts" / "gazebo_cmd_bridge.py",
    ("rt_sim", "wheel_odometry_covariance_node.py"): (
        RT_SIM / "scripts" / "wheel_odometry_covariance_node.py"
    ),
    ("rt_perception", "lane_detector_node.py"): RT_PERCEPTION / "scripts" / "lane_detector_node.py",
    ("rt_perception", "lidar_obstacle_node.py"): RT_PERCEPTION / "scripts" / "lidar_obstacle_node.py",
    ("rt_planning", "route_planner_node.py"): RT_PLANNING / "scripts" / "route_planner_node.py",
    ("rt_planning", "obstacle_avoider_node.py"): RT_PLANNING / "scripts" / "obstacle_avoider_node.py",
    ("rt_decision", "decision_node.py"): RT_DECISION / "scripts" / "decision_node.py",
}


# --- yardımcılar -----------------------------------------------------------------------------


def _read(path: Path) -> str:
    assert path.is_file(), f"beklenen dosya yok: {path}"
    return path.read_text(encoding="utf-8")


def _find_node_calls(launch_file: Path) -> list[ast.Call]:
    tree = ast.parse(_read(launch_file), filename=str(launch_file))
    calls = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        name = func.id if isinstance(func, ast.Name) else getattr(func, "attr", None)
        if name == "Node":
            calls.append(node)
    return calls


def _extract_node_specs(launch_file: Path) -> list[tuple[str, str]]:
    """launch dosyasındaki Node(package=..., executable=...) çiftlerini literal sabitler için
    çıkarır; dinamik (OpaqueFunction içinde hesaplanan) değerler atlanır."""
    specs = []
    for call in _find_node_calls(launch_file):
        kwargs = {kw.arg: kw.value for kw in call.keywords}
        pkg_node = kwargs.get("package")
        exe_node = kwargs.get("executable")
        if isinstance(pkg_node, ast.Constant) and isinstance(exe_node, ast.Constant):
            specs.append((pkg_node.value, exe_node.value))
    return specs


def _missing_env_lines(launch_file: Path) -> list[int]:
    return [
        call.lineno
        for call in _find_node_calls(launch_file)
        if not any(kw.arg == "env" for kw in call.keywords)
    ]


def _creates_publisher(source_text: str, msg_type: str, topic: str) -> bool:
    escaped_topic = re.escape(topic)
    py_pattern = rf"create_publisher\(\s*{msg_type}\s*,\s*['\"]{escaped_topic}['\"]"
    cpp_pattern = rf"create_publisher<[\w:]*{msg_type}>\(\s*['\"]{escaped_topic}['\"]"
    return bool(re.search(py_pattern, source_text)) or bool(re.search(cpp_pattern, source_text))


def _creates_subscription(source_text: str, msg_type: str, topic: str) -> bool:
    escaped_topic = re.escape(topic)
    py_pattern = rf"create_subscription\(\s*{msg_type}\s*,\s*['\"]{escaped_topic}['\"]"
    cpp_pattern = rf"create_subscription<[\w:]*{msg_type}>\(\s*['\"]{escaped_topic}['\"]"
    return bool(re.search(py_pattern, source_text)) or bool(re.search(cpp_pattern, source_text))


# --- M1.1: mesaj şeması (colcon build beklemeden hızlı statik kilit) --------------------------


def test_vehicle_cmd_msg_carries_header_for_final_safety_stamp():
    text = _read(RT_MSGS / "msg" / "VehicleCmd.msg")
    assert "std_msgs/Header header" in text


def test_vehicle_state_msg_matches_plan_schema():
    text = _read(RT_MSGS / "msg" / "VehicleState.msg")
    for expected in [
        "std_msgs/Header header",
        "float32 speed",
        "float32 steering_angle",
        "float32 brake",
        "uint8 MODE_MANUAL=0",
        "uint8 MODE_AUTONOMOUS=1",
        "uint8 MODE_EMERGENCY=2",
        "uint8 mode",
        "bool   estop_pressed",
        "bool   actuation_ready",
        "bool   armed",
        "uint32 fault_code",
    ]:
        assert expected in text, f"VehicleState.msg içinde eksik alan: {expected!r}"


def test_safety_node_restamps_final_cmd_header():
    text = _read(RT_SAFETY / "src" / "safety_node.cpp")
    assert "final_cmd.header.stamp" in text
    assert "final_cmd.header.frame_id" in text


# --- M1.2 madde 1: ekf_local yalnız /vehicle/odometry okur ------------------------------------


def test_ekf_local_odom_source_is_common_vehicle_odometry_topic():
    params = yaml.safe_load(_read(RT_BRINGUP / "config" / "ekf_local.yaml"))
    odom0 = params["ekf_local_node"]["ros__parameters"]["odom0"]
    assert odom0 == "/vehicle/odometry", (
        f"ekf_local.yaml odom0={odom0!r}; ortak sözleşme /vehicle/odometry olmalı "
        "(GERCEK_DONANIM_ENTEGRASYON_PLANI.md M2.4/M6 açık)"
    )


# --- M1.2 madde 2: sim state producer /vehicle/state VE /vehicle/odometry yayınlar ------------


def test_sim_state_producer_publishes_shared_state_and_odometry_topics():
    text = _read(RT_SIM / "scripts" / "wheel_odometry_covariance_node.py")
    assert _creates_publisher(text, "VehicleState", "/vehicle/state")
    assert _creates_publisher(text, "Odometry", "/vehicle/odometry"), (
        "sim state adaptörü henüz ortak /vehicle/odometry üretmiyor "
        "(GERCEK_DONANIM_ENTEGRASYON_PLANI.md M2.4 açık)"
    )


# --- M1.2 madde 3: üretim hardware node /cmd dinler, /cmd yayınlamaz --------------------------


def test_hardware_facing_nodes_subscribe_cmd_but_never_publish_it():
    candidates = [
        RT_HW_INTERFACE / "scripts" / "hw_gpio_node.py",
        RT_HW_INTERFACE / "src" / "hw_interface_node.cpp",
    ]
    for source_path in candidates:
        text = _read(source_path)
        assert _creates_subscription(text, "VehicleCmd", "/cmd"), (
            f"{source_path.name} /cmd'yi dinlemiyor"
        )
        assert not _creates_publisher(text, "VehicleCmd", "/cmd"), (
            f"{source_path.name} /cmd'ye yayın yapıyor — safety_node tek kapı kuralını bozar"
        )


# --- M1.2 madde 4: production launch'larda /cmd yayınlayan tek executable safety_node'dur -----


def test_only_safety_node_publishes_final_cmd_in_production_launches():
    offenders = []
    for launch_file in PRODUCTION_LAUNCH_FILES:
        for pkg, exe in _extract_node_specs(launch_file):
            if not pkg.startswith("rt_"):
                continue  # üçüncü taraf (Nav2/robot_localization) rt_msgs'e bağımlı değil
            if (pkg, exe) == ("rt_safety", "safety_node"):
                continue
            source_path = _RT_EXECUTABLE_SOURCES.get((pkg, exe))
            if source_path is None or not source_path.is_file():
                continue
            text = _read(source_path)
            if _creates_publisher(text, "VehicleCmd", "/cmd"):
                offenders.append(f"{pkg}/{exe} ({launch_file.name})")
    assert not offenders, f"/cmd'yi safety_node dışında yayınlayan düğümler: {offenders}"


# --- M1.2 madde 5: sensör frame/topic adları iki backend'de aynı ------------------------------


def test_camera_and_lidar_frames_match_between_sim_and_real_backend():
    gazebo_xacro = _read(RT_DESCRIPTION / "urdf" / "robotaksi.gazebo.xacro")
    assert "<gz_frame_id>camera_link</gz_frame_id>" in gazebo_xacro
    assert "<gz_frame_id>laser_link</gz_frame_id>" in gazebo_xacro

    real_sensors = _read(RT_BRINGUP / "launch" / "sensors.launch.py")
    assert "'frame_id': 'camera_link'" in real_sensors
    assert "'frame_id': 'laser_link'" in real_sensors

    bridge_entries = yaml.safe_load(_read(RT_SIM / "config" / "bridge.yaml"))
    bridge_topics = {entry["ros_topic_name"] for entry in bridge_entries}
    required_shared_topics = {
        "/scan", "/camera/image_raw", "/camera/camera_info", "/imu/data", "/gps/fix",
    }
    assert required_shared_topics <= bridge_topics


def test_real_imu_and_gps_drivers_are_wired_into_sensor_launch():
    """M6.4/M6.5 açık: gerçek IMU/GPS sürücüsü sensors.launch.py'de henüz yok."""
    real_sensors = _read(RT_BRINGUP / "launch" / "sensors.launch.py")
    assert "/imu/data" in real_sensors, (
        "gerçek IMU sürücüsü henüz bringup'a bağlı değil (GERCEK_DONANIM_ENTEGRASYON_PLANI.md M6.5)"
    )
    assert "/gps/fix" in real_sensors, (
        "gerçek GPS sürücüsü henüz bringup'a bağlı değil (GERCEK_DONANIM_ENTEGRASYON_PLANI.md M6.4)"
    )


# --- M1.2 madde 6: bütün launch node'ları domain 71 env kalıbını taşır ------------------------


def test_all_production_launch_nodes_carry_domain_71_env():
    for launch_file in PRODUCTION_LAUNCH_FILES:
        missing = _missing_env_lines(launch_file)
        assert not missing, (
            f"{launch_file.relative_to(REPO_ROOT)} içinde env= taşımayan Node(...) çağrıları "
            f"(satır): {missing}"
        )
