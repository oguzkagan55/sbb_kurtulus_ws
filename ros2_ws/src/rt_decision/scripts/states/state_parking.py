"""PARKING durumu: park yeri hedefini bir kez hesaplayip onbelleğe alir, REEDS_SHEPP ile gider (Feature 1.6, 5.5)."""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import SystemState

from rt_decision.states.state_controller_base import ControllerOutput, DirectOverrideOutput, NavGoalOutput, StateController


class StateParking(StateController):
    state_id = SystemState.PARKING

    def on_enter(self, ctx) -> None:
        if ctx.cached_parking_pose is None:
            ctx.parking_spot_wait_start_sec = _now_sec(ctx)

    def on_exit(self, ctx) -> None:
        ctx.parking_spot_wait_start_sec = None

    def tick(self, ctx) -> Optional[ControllerOutput]:
        if ctx.cached_parking_pose is None:
            if ctx.detected_parking_pose is not None:
                ctx.cached_parking_pose = ctx.detected_parking_pose
            else:
                timeout = ctx.node.get_parameter('parking_spot_timeout_sec').value
                if ctx.parking_spot_wait_start_sec is not None and _now_sec(ctx) - ctx.parking_spot_wait_start_sec >= timeout:
                    # Feature 1.6: "Gecerli bir alan tespit edilemezse: sinirli yeniden deneme,
                    # sonra paylasilan 'manevra basarisiz' fallback." Burada tespit hic gelmiyorsa
                    # zaman-asimi sinirli-yeniden-deneme yerine gecer (parking_spot_detector_node
                    # suruyu istekle degil devamli yayinliyor - bkz. Feature 5.5).
                    return DirectOverrideOutput(stop=True)
                return None

        return NavGoalOutput(pose=ctx.cached_parking_pose, planner_id='REEDS_SHEPP')

    def _check_state_transition(self, ctx) -> Optional[int]:
        if ctx.nav_goal_status == 'SUCCEEDED':
            ctx.cached_parking_pose = None
            if ctx.is_last_segment():
                return SystemState.FINISH
            ctx.segment_index += 1
            return SystemState.NAVIGATING
        return None


def _now_sec(ctx) -> float:
    return ctx.node.get_clock().now().nanoseconds * 1e-9
