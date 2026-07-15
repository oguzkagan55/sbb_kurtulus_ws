"""MANUAL durumu: operator kontrolde, rt_decision komut uretmez (Feature 1.6)."""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import SystemState

from rt_decision.states.state_controller_base import ControllerOutput, StateController


class StateManual(StateController):
    state_id = SystemState.MANUAL

    def on_enter(self, ctx) -> None:
        # Nav2'nin bayat bir hedefe karsi planlamaya devam etmemesi icin aktif goreve iptal isteği
        # birak; gercek action-client iptalini decision_node.py yapar (state siniflari I/O yapmaz).
        ctx.cancel_nav_goal_requested = True
        ctx.nav_goal_status = 'IDLE'

    def tick(self, ctx) -> Optional[ControllerOutput]:
        return None  # drivetrain_node bu modda nav2_translation_node'u zaten yoksayar

    def _check_state_transition(self, ctx) -> Optional[int]:
        if not ctx.mode_request_manual:
            # Kaldigi yerden degil, her zaman NAVIGATING'den devam - yari-tamamlanmis bir
            # SIGN_ACTION/PARKING/WAIT_FOR_PASSENGER'i denetimsiz mudahaleden sonra varsaymak
            # guvensiz. decision_node.py'nin genel "previous_state_id = terk edilen durum" kurali
            # bunu zaten dogru saglar (bu gecisten sonra previous_state_id = MANUAL olur, PARKING
            # gibi eski bir deger degil) - burada ayrica temizlemeye gerek yok.
            return SystemState.NAVIGATING
        return None
