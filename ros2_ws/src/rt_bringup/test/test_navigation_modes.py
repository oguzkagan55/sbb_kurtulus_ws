import importlib.util
from pathlib import Path

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def _load_yaml(relative_path):
    with (PACKAGE_ROOT / relative_path).open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def _load_launch_module():
    path = PACKAGE_ROOT / "launch" / "nav2_autonomy.launch.py"
    spec = importlib.util.spec_from_file_location("nav2_autonomy_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_static_profile_remains_the_default_full_map_configuration():
    params = _load_yaml("config/nav2_params.yaml")
    global_costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]

    assert global_costmap["rolling_window"] is False
    assert "static_layer" in global_costmap["plugins"]


def test_mapless_overlay_is_rolling_obstacle_only_and_fail_safe():
    params = _load_yaml("config/mapless_mode.yaml")
    local_costmap = params["local_costmap"]["local_costmap"]["ros__parameters"]
    global_costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]

    assert local_costmap["plugins"] == ["obstacle_layer", "inflation_layer"]
    assert global_costmap["rolling_window"] is True
    assert type(global_costmap["width"]) is int
    assert type(global_costmap["height"]) is int
    assert global_costmap["global_frame"] == "odom"
    assert global_costmap["plugins"] == ["obstacle_layer", "inflation_layer"]
    assert params["bt_navigator"]["ros__parameters"]["global_frame"] == "odom"
    assert params["route_planner_node"]["ros__parameters"]["planning_mode"] == "direct"
    assert params["route_planner_node"]["ros__parameters"]["odometry_topic"] == "/odometry/local"
    assert params["route_planner_node"]["ros__parameters"]["direct_frame_id"] == "odom"
    assert params["decision_node"]["ros__parameters"]["odometry_topic"] == "/odometry/local"
    assert params["decision_node"]["ros__parameters"]["route_merge_via_segments"] is False
    assert params["decision_node"]["ros__parameters"]["nav_unstick_max_attempts"] == 0


def test_launch_mode_controls_map_server_lifecycle_membership():
    module = _load_launch_module()

    assert module._navigation_mode_settings("static")[1:] == (
        True,
        [
            "map_server",
            "controller_server",
            "planner_server",
            "behavior_server",
            "bt_navigator",
        ],
    )
    assert module._navigation_mode_settings("mapless")[1:] == (
        False,
        ["controller_server", "planner_server", "behavior_server", "bt_navigator"],
    )
    with pytest.raises(ValueError):
        module._navigation_mode_settings("invalid")
