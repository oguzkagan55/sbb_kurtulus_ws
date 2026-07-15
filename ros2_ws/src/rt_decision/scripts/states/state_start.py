"""START durumu: baslangic hazirlik gate'leri gecene kadar bekler (Feature 1.6)."""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import SystemState

from rt_decision.states.state_controller_base import ControllerOutput, StateController


class StateStart(StateController):
    state_id = SystemState.START

    def tick(self, ctx) -> Optional[ControllerOutput]:
        if not self._all_gates_pass(ctx):
            ctx.node.get_logger().warn(
                f"START: hazirlik gate'leri henuz tamamlanmadi. "
                f"Odom: {ctx.odometry_fresh}, "
                f"Rota: feasible={ctx.route_feasible} segments={len(ctx.route_segments)}, "
                f"Nav2: {ctx.nav2_server_ready}, "
                f"Estop: {ctx.estop_active}",
                throttle_duration_sec=5.0,
            )
        return None

    def _check_state_transition(self, ctx) -> Optional[int]:
        if self._all_gates_pass(ctx):
            return SystemState.NAVIGATING
        return None

    @staticmethod
    def _all_gates_pass(ctx) -> bool:
        return (
            ctx.odometry_fresh
            and ctx.route_feasible
            and len(ctx.route_segments) > 0
            and ctx.nav2_server_ready
            and not ctx.estop_active
        )
