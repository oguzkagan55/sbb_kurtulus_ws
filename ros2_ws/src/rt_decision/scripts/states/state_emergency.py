"""EMERGENCY durumu: estop/watchdog/kurtarilamaz hata - safety_node'un bagimsiz E-stop mekanizmasina
ek bir katman olarak dogrudan dur komutu uretir (Feature 1.6)."""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import SystemState

from rt_decision.states.state_controller_base import ControllerOutput, DirectOverrideOutput, StateController


class StateEmergency(StateController):
    state_id = SystemState.EMERGENCY

    def tick(self, ctx) -> Optional[ControllerOutput]:
        return DirectOverrideOutput(stop=True)

    def _check_state_transition(self, ctx) -> Optional[int]:
        if not ctx.estop_active and not ctx.watchdog_fault:
            # Sessiz otomatik-devam yok: operator /decision/mode_request ile MANUAL'a girip
            # oradan bilerek NAVIGATING'e donmeli.
            return SystemState.MANUAL
        return None
