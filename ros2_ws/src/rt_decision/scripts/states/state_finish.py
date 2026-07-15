"""FINISH durumu: gorev tamamlandi, sinirsiz dur, tani yayinla (Feature 1.6)."""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import SystemState

from rt_decision.states.state_controller_base import ControllerOutput, DirectOverrideOutput, StateController


class StateFinish(StateController):
    state_id = SystemState.FINISH

    def on_enter(self, ctx) -> None:
        ctx.node.get_logger().info('FINISH: gorev tamamlandi.')

    def tick(self, ctx) -> Optional[ControllerOutput]:
        return DirectOverrideOutput(stop=True)

    def _check_state_transition(self, ctx) -> Optional[int]:
        return None  # Normal calismada terminal; sadece EMERGENCY/MANUAL universal preemption cikar.
