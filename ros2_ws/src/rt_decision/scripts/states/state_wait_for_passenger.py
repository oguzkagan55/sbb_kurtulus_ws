"""WAIT_FOR_PASSENGER durumu: NAVIGATING'in PASSENGER-tipli varisiyla girilir - arac zaten
duraktadir (route_graph.py'nin durak POI'sine kadar surulmustur) - sabit bekleme suresi sonunda
gorevi surdurur (ROTA_PLANLAYICI_PLANI.md M5, Feature 1.6).

Nav2'ye kendi basina hedef GONDERMEZ: varis NAVIGATING tarafindan zaten tamamlanmis olarak
gelinir. Olasi yeniden-yaklasim (preemption sonrasi vb.) NAVIGATING'in kalan-poz dilimlemesiyle
(_remaining_poses) ele alinir - burada ayri bir kod yolu yoktur (eski nav-yeniden-gonderme dali
ve _pose_from_point cross-import'u kaldirildi).
"""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import SystemState

from rt_decision.states.state_controller_base import ControllerOutput, DirectOverrideOutput, StateController


class StateWaitForPassenger(StateController):
    state_id = SystemState.WAIT_FOR_PASSENGER

    def on_enter(self, ctx) -> None:
        # dwell_timer_elapsed_sec (biriktirmeli sayac) burada SIFIRLANMAZ - yaya/isik SIGN_ACTION
        # tarafindan ic ice preempt edilip buraya donulurse (on_exit onceden biriktirmisti) kaldigi
        # yerden devam eder; taze bir ilk giriste zaten 0.0'dir.
        ctx.dwell_timer_start_sec = _now_sec(ctx)

    def on_exit(self, ctx) -> None:
        if ctx.dwell_timer_start_sec is not None:
            ctx.dwell_timer_elapsed_sec += _now_sec(ctx) - ctx.dwell_timer_start_sec
            ctx.dwell_timer_start_sec = None

    def tick(self, ctx) -> Optional[ControllerOutput]:
        return DirectOverrideOutput(stop=True)

    def _check_state_transition(self, ctx) -> Optional[int]:
        if ctx.dwell_timer_start_sec is None:
            return None

        total_elapsed = ctx.dwell_timer_elapsed_sec + (_now_sec(ctx) - ctx.dwell_timer_start_sec)
        if total_elapsed < ctx.node.get_parameter('wait_for_passenger_dwell_sec').value:
            return None

        ctx.dwell_timer_start_sec = None
        ctx.dwell_timer_elapsed_sec = 0.0
        if ctx.is_last_segment():
            return SystemState.FINISH
        ctx.segment_index += 1
        return SystemState.NAVIGATING


def _now_sec(ctx) -> float:
    return ctx.node.get_clock().now().nanoseconds * 1e-9
