import importlib.util
import os
from pathlib import Path
import time

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("autonav_sim", ROOT / "autonav_sim.py")
AUTONAV = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(AUTONAV)

EXECUTABLE_ENTRYPOINTS = (
    "autonav_sim.py",
    "ros2_ws/src/rt_control/scripts/drivetrain_node.py",
    "ros2_ws/src/rt_control/scripts/keyboard_layer_node.py",
    "ros2_ws/src/rt_control/scripts/nav2_translation_node.py",
    "ros2_ws/src/rt_control/scripts/pure_pursuit_node.py",
    "ros2_ws/src/rt_control/scripts/speed_pid_node.py",
    "ros2_ws/src/rt_decision/scripts/decision_node.py",
    "ros2_ws/src/rt_hw_interface/scripts/hw_gpio_node.py",
    "ros2_ws/src/rt_hw_interface/scripts/teleop_keyboard.py",
    "ros2_ws/src/rt_localization/scripts/manual_mission_waypoints.py",
    "ros2_ws/src/rt_perception/scripts/lane_detector_node.py",
    "ros2_ws/src/rt_perception/scripts/lidar_obstacle_node.py",
    "ros2_ws/src/rt_perception/scripts/mock_sign_publisher.py",
    "ros2_ws/src/rt_planning/scripts/manual_nav_goal.py",
    "ros2_ws/src/rt_planning/scripts/obstacle_avoider_node.py",
    "ros2_ws/src/rt_planning/scripts/route_planner_node.py",
    "ros2_ws/src/rt_sim/scripts/gazebo_cmd_bridge.py",
    "ros2_ws/src/rt_sim/scripts/wheel_odometry_covariance_node.py",
    "ros2_ws/src/rt_sim/worlds/generate_track.py",
)


def test_python_entrypoints_are_executable():
    missing_execute_bit = [
        path for path in EXECUTABLE_ENTRYPOINTS
        if not os.access(ROOT / path, os.X_OK)
    ]

    assert not missing_execute_bit, (
        f"Çalıştırma izni olmayan giriş noktaları: {missing_execute_bit}")


def test_embedded_monitor_code_compiles():
    compile(AUTONAV.MONITOR_CODE, "<autonav-monitor>", "exec")


def test_front_offset_display_uses_decision_tunable():
    decision_config = ROOT / "ros2_ws/src/rt_bringup/config/decision.yaml"

    assert AUTONAV._read_float_parameter(
        decision_config, "mission_goal_front_offset_m") == 1.5


def test_clock_parser_accepts_advancing_samples():
    output = """sec: 10
nanosec: 100
---
sec: 10
nanosec: 100
---
sec: 10
nanosec: 200
---
"""

    samples = AUTONAV._parse_clock_samples(output)

    assert samples == [10_000_000_100, 10_000_000_100, 10_000_000_200]
    assert AUTONAV._clock_samples_are_healthy(samples)


@pytest.mark.parametrize(
    "samples",
    (
        [1, 2],
        [1, 1, 1],
        [1, 3, 2],
    ),
)
def test_clock_health_rejects_short_stopped_or_backward_time(samples):
    assert not AUTONAV._clock_samples_are_healthy(samples)


def test_startup_monitor_events_are_accumulated():
    status = AUTONAV._new_startup_status()

    for line in (
        "PROBE_READY\n",
        "CLOCK_READY|1200000000\n",
        "ODOM_READY\n",
        "LIFECYCLE|bt_navigator|3|active\n",
        "ACTIONS|1|1\n",
        "NAV2_READY\n",
    ):
        AUTONAV._consume_monitor_line(status, line)

    assert status["probe_ready"]
    assert status["clock_ready"]
    assert status["odom_ready"]
    assert status["lifecycle"]["bt_navigator"] == (3, "active")
    assert status["actions"] == (True, True)
    assert status["nav2_ready"]


def test_startup_wait_has_a_wall_clock_deadline(tmp_path):
    monitor = AUTONAV._spawn_bash("sleep 30", env=dict(os.environ),
                                  stdout=-1, stderr=-1, text=True)
    started = time.monotonic()
    try:
        ready, error = AUTONAV._wait_for_startup_flag(
            AUTONAV._new_startup_status(),
            "nav2_ready",
            time.monotonic() + 0.05,
            monitor,
            tmp_path / "monitor.log",
        )
    finally:
        AUTONAV._stop_process_group("test monitor", monitor, timeout=1.0)

    assert not ready
    assert "duvar-saati" in error
    assert time.monotonic() - started < 1.0


def test_startup_wait_reports_clock_error_before_ready_flag(tmp_path):
    status = AUTONAV._new_startup_status()
    status["nav2_ready"] = True
    status["clock_error"] = (2_000_000_000, 1_000_000_000)

    ready, error = AUTONAV._wait_for_startup_flag(
        status,
        "nav2_ready",
        time.monotonic() + 1.0,
        None,
        tmp_path / "monitor.log",
    )

    assert not ready
    assert "1.000 saniye geriye sıçradı" in error


def test_nav2_timeout_diagnostic_reports_last_lifecycle_step(tmp_path):
    log_path = tmp_path / "autonomy.log"
    log_path.write_text(
        "[lifecycle_manager-9] Configuring controller_server\n"
        "[controller_server-5] Controller Server has FollowPath NavFollowPath controllers available.\n"
        "[controller_server-5] Failed init_port fastrtps_port7010\n",
        encoding="utf-8",
    )

    diagnostic = AUTONAV._nav2_log_diagnostic(log_path)

    assert "Configuring controller_server" in diagnostic
    assert "FollowPath NavFollowPath" in diagnostic
    assert "FastDDS SHM hatası=1" in diagnostic


def test_clock_uses_a_dedicated_clock_qos_bridge():
    sensor_config = yaml.safe_load(
        (ROOT / "ros2_ws/src/rt_sim/config/bridge.yaml").read_text(encoding="utf-8"))
    clock_config = yaml.safe_load(
        (ROOT / "ros2_ws/src/rt_sim/config/clock_bridge.yaml").read_text(
            encoding="utf-8"))
    launch_source = (
        ROOT / "ros2_ws/src/rt_sim/launch/sim.launch.py").read_text(encoding="utf-8")

    assert all(item["ros_topic_name"] != "/clock" for item in sensor_config)
    assert [item["ros_topic_name"] for item in clock_config] == ["/clock"]
    assert clock_config[0]["qos_profile"] == "CLOCK"
    assert "name='clock_bridge'" in launch_source
    assert "name='sensor_bridge'" in launch_source


def test_phase_four_does_not_spawn_ros_cli_pollers():
    source = (ROOT / "autonav_sim.py").read_text(encoding="utf-8")

    assert "ros2 action list" not in source
    assert "ros2 lifecycle get /bt_navigator" not in source


def test_clock_wait_reports_launch_exit_without_polling_dds(monkeypatch, tmp_path):
    log_path = tmp_path / "gazebo.log"
    log_path.write_text("ilk satır\nasıl hata\n", encoding="utf-8")

    class FinishedProcess:
        @staticmethod
        def poll():
            return 23

    def fail_on_dds_poll(*_args, **_kwargs):
        pytest.fail("Launch kapandıktan sonra DDS sorgulanmamalı")

    monkeypatch.setattr(AUTONAV, "_topic_publisher_count", fail_on_dds_poll)

    samples, error, launch_exited = AUTONAV._wait_for_sim_clock(
        "", {}, FinishedProcess(), log_path, attempts=60, retry_delay=0)

    assert samples is None
    assert launch_exited
    assert "kod=23" in error
    assert "asıl hata" in error


def test_run_lock_rejects_a_second_owner(tmp_path):
    lock_path = tmp_path / "autonav.lock"
    first = AUTONAV._acquire_run_lock(lock_path)
    try:
        with pytest.raises(AUTONAV.HarnessAlreadyRunning):
            AUTONAV._acquire_run_lock(lock_path)
    finally:
        AUTONAV._release_run_lock(first)

    second = AUTONAV._acquire_run_lock(lock_path)
    AUTONAV._release_run_lock(second)


def test_process_group_is_stopped():
    process = AUTONAV._spawn_bash("sleep 30", env=dict(os.environ))

    AUTONAV._stop_process_group("test", process, timeout=1.0)

    assert process.poll() is not None


def test_cleanup_preserves_failure_exit_code(tmp_path):
    lock_path = tmp_path / "cleanup.lock"
    AUTONAV.run_lock = AUTONAV._acquire_run_lock(lock_path)
    AUTONAV._cleanup_started = False
    AUTONAV.monitor_temp_path = None
    for process_name in (
        "gazebo_process",
        "autonomy_process",
        "waypoint_process",
        "monitor_process",
        "rviz_process",
        "lane_debug_process",
    ):
        setattr(AUTONAV, process_name, None)

    with pytest.raises(SystemExit) as exc_info:
        AUTONAV.cleanup(7, "beklenen test hatası")

    assert exc_info.value.code == 7
    AUTONAV._cleanup_started = False
