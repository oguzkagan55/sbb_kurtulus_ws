"""SIGN_DETECT durumu: dusuk bariyerli aday tespiti - hiz kelepceler, siniflandirma bekler (Feature 1.6, 2)."""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import SignDetection, SystemState

from rt_decision.states.state_controller_base import (
    ControllerOutput,
    DirectOverrideOutput,
    SpeedLimitOutput,
    StateController,
)

# SIGN_ACTION'in kendi ic-manevrayla (dur-devam-et / mecburi-yon reroute) ele aldigi turler.
_PLAIN_ACTION_SIGN_TYPES = (
    SignDetection.DUR,
    SignDetection.ADA_ETRAFINDA_DONUNUZ,
    SignDetection.GIRISI_OLMAYAN_YOL,
    SignDetection.ILERDEN_SAGA_MECBURI_YON,
    SignDetection.ILERDEN_SOLA_MECBURI_YON,
    SignDetection.ILERI_MECBURI_YON,
    SignDetection.ILERI_VE_SAG_MECBURI_YON,
    SignDetection.ILERI_VE_SOLA_MECBURI_YON,
    SignDetection.SAGA_DONULMEZ,
    SignDetection.SAGA_MECBURI_YON,
    SignDetection.SOLA_DONULMEZ,
    SignDetection.SOLA_MECBURI_YON,
)


class StateSignDetect(StateController):
    state_id = SystemState.SIGN_DETECT

    def tick(self, ctx) -> Optional[ControllerOutput]:
        cand = ctx.last_sign_candidate
        stop_distance = ctx.node.get_parameter('sign_detect_failsafe_distance').value
        if cand is not None and cand.distance <= stop_distance and not self._classified_in_time(ctx):
            # Feature 2: "hic siniflandirilmazsa mesafeye varildiginda tam durus" - sessiz gecis yok.
            return DirectOverrideOutput(stop=True)

        max_speed = ctx.node.get_parameter('sign_detect_speed_limit').value
        return SpeedLimitOutput(max_speed=max_speed)

    def _check_state_transition(self, ctx) -> Optional[int]:
        det = ctx.last_sign_detection
        if self._classified_in_time(ctx) and det is not ctx.active_sign_detection:
            if det.sign_type == SignDetection.PARK_YERI:
                self._consume_sign(ctx)
                return SystemState.PARKING
            if det.sign_type == SignDetection.DURAK:
                self._consume_sign(ctx)
                return SystemState.WAIT_FOR_PASSENGER
            if det.sign_type in _PLAIN_ACTION_SIGN_TYPES:
                # last_sign_detection burada TEMIZLENMEZ: SIGN_ACTION.on_enter tetikleyici
                # turunu belirlemek icin bunu okur, kendi cikisinda temizler.
                return SystemState.SIGN_ACTION
            # Serit tavsiyeleri / diger kategoriler: Nav2 hedefine dokunmadan NAVIGATING'e don
            self._consume_sign(ctx)
            return SystemState.NAVIGATING

        if ctx.last_sign_candidate is None:
            # Aday zaman asimina ugradi / kayboldu (decision_node.py'nin staleness temizligi)
            return SystemState.NAVIGATING

        return None

    @staticmethod
    def _classified_in_time(ctx) -> bool:
        det = ctx.last_sign_detection
        return bool(det is not None and det.valid)

    @staticmethod
    def _consume_sign(ctx) -> None:
        """Bir tespiti tepkiye donusturdukten sonra temizler - aksi halde ayni tespit sonsuza
        kadar ayni gecisi tekrar tetikler."""
        ctx.last_sign_candidate = None
        ctx.last_sign_candidate_stamp_sec = None
        ctx.last_sign_detection = None
        ctx.last_sign_detection_stamp_sec = None
