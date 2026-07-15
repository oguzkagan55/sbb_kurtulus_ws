import math

from geometry_msgs.msg import PoseStamped

from rt_decision.decision_context import DecisionContext
from rt_decision.states.state_controller_base import (
    DirectOverrideOutput,
    NavThroughPosesOutput,
    SpeedLimitOutput,
)
from rt_decision.states.state_navigating import (
    _continuous_segments,
    _essential_poses,
    _mission_finish_reached,
    _remaining_poses,
    _turn_pairs,
    _upcoming_turn_distance,
    StateNavigating,
)
from rt_msgs.msg import RouteSegment


def _pose(x, y, yaw=0.0):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


class _FakeNode:
    _PARAMETERS = {
        'route_final_min_spacing': 8.0,
        'route_checkpoint_min_yaw_deg': 10.0,
        'route_checkpoint_max_spacing': 12.0,
        'route_turn_entry_setback': 12.0,
        'route_merge_via_segments': True,
        'route_corner_slowdown_distance': 12.0,
        'route_corner_max_speed': 1.2,
        'route_corner_exit_yaw_tolerance_deg': 15.0,
        'mission_goal_front_offset_m': 1.5,
        'mission_goal_tolerance_m': 1.0,
    }

    def get_parameter(self, name):
        return type('Parameter', (), {'value': self._PARAMETERS[name]})()


def _turning_segment():
    segment = RouteSegment()
    segment.poses = [
        _pose(0, 0),
        _pose(8, 0),
        _pose(16, 0),
        _pose(24, 0),
        _pose(32, 0),
        _pose(38, 2, math.pi / 2.0),
        _pose(38, 10, math.pi / 2.0),
    ]
    return segment


def test_essential_poses_keep_turn_and_exact_final_goal():
    poses = list(_turning_segment().poses)

    selected = _essential_poses(
        poses, 8.0, math.radians(10.0), 12.0, 12.0)

    assert [(p.pose.position.x, p.pose.position.y) for p in selected] == [
        (16.0, 0.0),
        (38.0, 2.0),
        (38.0, 10.0),
    ]
    assert selected[-1] is poses[-1]


def test_remaining_poses_drop_passed_turn_but_never_drop_final_goal():
    selected = _essential_poses(
        list(_turning_segment().poses), 8.0, math.radians(10.0), 12.0, 12.0)

    remaining = _remaining_poses(selected, _pose(38, 3, math.pi / 2.0))

    assert [(p.pose.position.x, p.pose.position.y) for p in remaining] == [
        (38.0, 10.0),
    ]
    assert _remaining_poses(selected, _pose(38, 10))[-1] is selected[-1]


def test_remaining_poses_keep_future_turn_whose_heading_faces_vehicle():
    # h1 kama regresyonu (35,10 35,20 0,0): rotanın ilerisindeki güney-dönüşü pozunun yönü
    # (yaw=-90) araca doğru bakar; poz-başına yarım-düzlem filtresi onu yanlışlıkla 'geçilmiş'
    # sayıp atınca Smac dogleg üzerinden şeritler arası diyagonal kısayol planlıyordu.
    checkpoints = [
        _pose(34.99, 42.23, math.pi),          # batı dönüş çıkışı - araç önünde
        _pose(15.95, 35.79, -math.pi / 2.0),   # güney dönüşü - yönü araca dönük
        _pose(0.0, 0.0, -math.pi / 2.0),       # kesin son hedef
    ]

    remaining = _remaining_poses(checkpoints, _pose(38.25, 20.0, math.pi / 2.0))

    assert [(p.pose.position.x, p.pose.position.y) for p in remaining] == [
        (34.99, 42.23),
        (15.95, 35.79),
        (0.0, 0.0),
    ]


def test_finish_uses_vehicle_front_point_instead_of_base_link():
    segment = RouteSegment()
    segment.end_type = RouteSegment.END_FINISH
    segment.poses = [_pose(0.0, 0.0)]
    vehicle = _pose(0.0, 1.5, -math.pi / 2.0)

    assert _mission_finish_reached(segment, vehicle, True, 1.5, 1.0)


def test_finish_front_capture_requests_clean_nav_completion_and_stop():
    segment = RouteSegment()
    segment.end_type = RouteSegment.END_FINISH
    segment.poses = [_pose(20.0, 0.0)]
    ctx = DecisionContext(node=_FakeNode())
    ctx.route_segments = [segment]
    ctx.route_feasible = True
    ctx.current_pose = _pose(18.6, 0.0)
    ctx.nav_goal_status = 'ACTIVE'

    output = StateNavigating().tick(ctx)

    assert isinstance(output, DirectOverrideOutput)
    assert output.stop
    assert ctx.complete_nav_goal_requested


def test_front_capture_does_not_complete_nonfinal_via():
    segment = RouteSegment()
    segment.end_type = RouteSegment.END_VIA
    segment.poses = [_pose(20.0, 0.0)]
    ctx = DecisionContext(node=_FakeNode())
    ctx.route_segments = [segment]
    ctx.route_feasible = True
    ctx.current_pose = _pose(18.5, 0.0)
    ctx.nav_goal_status = 'ACTIVE'

    StateNavigating().tick(ctx)

    assert not ctx.complete_nav_goal_requested


def test_navigating_dispatches_one_continuous_dubins_segment():
    ctx = DecisionContext(node=_FakeNode())
    ctx.route_segments = [_turning_segment()]
    ctx.route_feasible = True
    ctx.current_pose = _pose(0, 0)

    output = StateNavigating().tick(ctx)

    assert isinstance(output, NavThroughPosesOutput)
    assert output.planner_id == 'DUBIN'
    assert [(pose.pose.position.x, pose.pose.position.y) for pose in output.poses] == [
        (16.0, 0.0),
        (38.0, 2.0),
        (38.0, 10.0),
    ]


def test_reeds_shepp_is_selected_only_when_recovery_is_explicitly_armed():
    ctx = DecisionContext(node=_FakeNode())
    ctx.route_segments = [_turning_segment()]
    ctx.route_feasible = True
    ctx.current_pose = _pose(0, 0)
    ctx.nav_use_reeds_shepp_recovery = True

    output = StateNavigating().tick(ctx)

    assert isinstance(output, NavThroughPosesOutput)
    assert output.planner_id == 'REEDS_SHEPP_NAV'


def test_navigating_caps_speed_while_approaching_turn():
    ctx = DecisionContext(node=_FakeNode())
    ctx.route_segments = [_turning_segment()]
    ctx.route_feasible = True
    ctx.current_pose = _pose(30, 0)
    ctx.nav_goal_status = 'ACTIVE'

    output = StateNavigating().tick(ctx)

    assert isinstance(output, SpeedLimitOutput)
    assert output.max_speed == 1.2


def test_turn_slowdown_stays_active_until_exit_heading_is_aligned():
    poses = list(_turning_segment().poses)
    turns = _turn_pairs(poses, math.radians(10.0))
    tolerance = math.radians(15.0)

    assert _upcoming_turn_distance(turns, _pose(38, 1), tolerance) == 1.0
    assert _upcoming_turn_distance(
        turns, _pose(38, 3, math.radians(50.0)), tolerance) == 1.0
    assert _upcoming_turn_distance(
        turns, _pose(38, 3, math.pi / 2.0), tolerance) is None


def test_turn_approach_setback_and_exit_are_preserved_as_nav2_anchors():
    selected = _essential_poses(
        list(_turning_segment().poses), 8.0, math.radians(10.0), 12.0, 12.0)

    assert [(pose.pose.position.x, pose.pose.position.y) for pose in selected[:2]] == [
        (16.0, 0.0),
        (38.0, 2.0),
    ]
    assert all(pose.pose.position.x != 32.0 for pose in selected)


def test_long_straight_gets_sparse_lane_anchors():
    poses = [_pose(x, -1.75) for x in range(0, 49, 4)]

    selected = _essential_poses(
        poses, 8.0, math.radians(10.0), 12.0, 12.0)

    assert [(pose.pose.position.x, pose.pose.position.y) for pose in selected] == [
        (12.0, -1.75),
        (24.0, -1.75),
        (36.0, -1.75),
        (48.0, -1.75),
    ]


def test_via_segments_are_one_action_and_keep_each_via_endpoint():
    first = RouteSegment()
    first.end_type = RouteSegment.END_VIA
    first.poses = [_pose(0, 0), _pose(10, 0)]
    second = RouteSegment()
    second.end_type = RouteSegment.END_VIA
    second.poses = [_pose(10, 0), _pose(20, 0)]
    final = RouteSegment()
    final.end_type = RouteSegment.END_FINISH
    final.poses = [_pose(20, 0), _pose(30, 0)]
    ctx = DecisionContext(node=_FakeNode())
    ctx.route_segments = [first, second, final]
    ctx.route_feasible = True
    ctx.current_pose = _pose(0, 0)

    output = StateNavigating().tick(ctx)

    assert isinstance(output, NavThroughPosesOutput)
    assert [(pose.pose.position.x, pose.pose.position.y) for pose in output.poses] == [
        (10.0, 0.0),
        (20.0, 0.0),
    ]
    assert ctx.nav_segment_span == 2
    assert len(_continuous_segments(ctx.route_segments, 0)) == 2


def test_mapless_mode_dispatches_only_the_next_via_for_a_rolling_costmap():
    first = RouteSegment()
    first.end_type = RouteSegment.END_VIA
    first.poses = [_pose(10, 0)]
    second = RouteSegment()
    second.end_type = RouteSegment.END_VIA
    second.poses = [_pose(20, 0)]
    final = RouteSegment()
    final.end_type = RouteSegment.END_FINISH
    final.poses = [_pose(30, 0)]
    node = _FakeNode()
    node._PARAMETERS = dict(node._PARAMETERS, route_merge_via_segments=False)
    ctx = DecisionContext(node=node)
    ctx.route_segments = [first, second, final]
    ctx.route_feasible = True
    ctx.current_pose = _pose(0, 0)

    output = StateNavigating().tick(ctx)

    assert isinstance(output, NavThroughPosesOutput)
    assert [(pose.pose.position.x, pose.pose.position.y) for pose in output.poses] == [
        (10.0, 0.0),
    ]
    assert ctx.nav_segment_span == 1
    assert len(_continuous_segments(ctx.route_segments, 0, False)) == 1


def test_completed_combined_action_advances_to_its_terminal_segment():
    first = RouteSegment()
    first.end_type = RouteSegment.END_VIA
    first.poses = [_pose(0, 0), _pose(10, 0)]
    second = RouteSegment()
    second.end_type = RouteSegment.END_VIA
    second.poses = [_pose(10, 0), _pose(20, 0)]
    final = RouteSegment()
    final.end_type = RouteSegment.END_FINISH
    final.poses = [_pose(20, 0), _pose(30, 0)]
    ctx = DecisionContext(node=_FakeNode())
    ctx.route_segments = [first, second, final]
    ctx.route_feasible = True
    ctx.current_pose = _pose(0, 0)
    ctx.nav_segment_span = 2
    ctx.nav_goal_status = 'SUCCEEDED'
    controller = StateNavigating()

    controller.tick(ctx)
    transition = controller._check_state_transition(ctx)

    assert transition is None
    assert ctx.segment_index == 2
    assert ctx.nav_segment_span == 1
