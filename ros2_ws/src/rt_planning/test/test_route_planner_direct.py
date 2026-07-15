import math
from types import SimpleNamespace

from rclpy.time import Time

from route_planner_node import RoutePlannerNode
from rt_msgs.msg import RouteSegment


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def _fake_direct_node(points, *, max_leg_distance=25.0):
    node = object.__new__(RoutePlannerNode)
    node._mission_waypoints = [SimpleNamespace(x=x, y=y) for x, y in points]
    node._route_progress = 0
    node._route_id = 10
    node._direct_restriction_error = None
    node._last_plan_feasible = None
    node._last_route_edges = None
    node._route_pub = _Publisher()
    parameters = {
        "direct_frame_id": "map",
        "direct_max_leg_distance": max_leg_distance,
    }
    node.get_parameter = lambda name: SimpleNamespace(value=parameters[name])
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=1.0))
    node.get_logger = lambda: SimpleNamespace(
        info=lambda *a, **k: None,
        warn=lambda *a, **k: None,
        error=lambda *a, **k: None,
    )
    return node


def _yaw(pose):
    return 2.0 * math.atan2(
        pose.pose.orientation.z, pose.pose.orientation.w)


def test_direct_mode_publishes_one_segment_per_raw_waypoint():
    node = _fake_direct_node([(10.0, 0.0), (10.0, 10.0)])

    node._solve_direct_and_publish(0.0, 0.0, 0.0)

    msg = node._route_pub.messages[-1]
    assert msg.feasible
    assert msg.header.frame_id == "map"
    assert msg.route_id == 11
    assert [segment.end_type for segment in msg.segments] == [
        RouteSegment.END_VIA,
        RouteSegment.END_FINISH,
    ]
    assert [len(segment.poses) for segment in msg.segments] == [1, 1]
    assert math.isclose(_yaw(msg.segments[0].poses[0]), math.pi / 2.0)
    assert math.isclose(_yaw(msg.segments[1].poses[0]), math.pi / 2.0)


def test_direct_mode_rejects_a_goal_outside_the_rolling_window_budget():
    node = _fake_direct_node([(10.0, 0.0), (40.0, 0.0)], max_leg_distance=25.0)

    node._solve_direct_and_publish(0.0, 0.0, 0.0)

    msg = node._route_pub.messages[-1]
    assert not msg.feasible
    assert "ara waypoint gerekli" in msg.error
    assert not msg.segments


def test_direct_mode_republishes_after_nav2_blockage_without_graph_access():
    node = _fake_direct_node([(10.0, 0.0)])
    node._planning_mode = "direct"
    dirty_calls = []
    node._mark_dirty = lambda: dirty_calls.append(True)

    node._blockage_cb(SimpleNamespace(route_id=node._route_id))

    assert dirty_calls == [True]
