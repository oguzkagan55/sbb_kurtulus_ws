"""SIGN_ACTION durumu: tabela/yaya/isik tetiklemesine gore dogrudan mudahale veya kenar-yasagi
yayini uretir (Feature 1, 1.6, 2; ROTA_PLANLAYICI_PLANI.md M6).

Iki alt-tetikleyici ayri ele alinir (Feature 1'in "key nuance"si):
  - PEDESTRIAN_LIGHT: near-EMERGENCY, direct_override(stop). Duz-tabela islemi surerken bile
    araya girer (asagida _maybe_upgrade_to_pedestrian_light).
  - PLAIN_SIGN: DUR icin dur-devam-et (sabit sureli); yasak-yon/mecburi-yon tabelalari icin
    `RoadRestrictionOutput` (/planning/road_restriction) yayinlanir - route_planner_node bunu
    kenar-yasagina cevirip ASENKRON yeniden cozer (SIGN_ACTION sonucunu beklemez, route_id
    degisimi decision_node'da iptal/yeniden-gonderimi kendiliginden tetikler). Eskiden burada
    senkron bir NavigateToPose ara-hedefi (sabit sapma heuristigiyle) uretilir, yasak-yon/ada
    tabelalari ise sadece log'lanip gorev kuyrugundan sapmadan gecilirdi (acik bosluk,
    HANDOFF.md) - graf-tabanli rota planlayici (M1-M5) bu bosluğu kapatti, ikisi de artik ayni
    RoadRestrictionOutput mekanizmasindan geciyor.
"""
from __future__ import annotations

from typing import Optional

from rt_msgs.msg import RoadRestriction, SignDetection, SystemState

from rt_decision.states.state_controller_base import (
    ControllerOutput,
    DirectOverrideOutput,
    RoadRestrictionOutput,
    StateController,
    TRIGGER_PEDESTRIAN_LIGHT,
    TRIGGER_PLAIN_SIGN,
)

_PEDESTRIAN_LIGHT_TYPES = (SignDetection.PEDESTRIAN, SignDetection.RED_LIGHT)

# Tabela -> RoadRestriction eslemesi (ROS'suz, dict-lookup - build'siz test edilebilir).
# ILERI_VE_SAG/SOLA_MECBURI_YON ve ADA_ETRAFINDA_DONUNUZ KASITLI olarak burada YOK (no-op):
# ilk ikisi "duz VEYA o yon" izin verir - tek bir ONLY_* kisitiyla temsil edilemez (iki hareket
# serbest, sadece biri yasak); donel kavsak zaten CCW dolasim olarak modellendi, ek kisit gerekmez.
_SIGN_TO_RESTRICTION = {
    SignDetection.SAGA_DONULMEZ: RoadRestriction.BAN_RIGHT,
    SignDetection.SOLA_DONULMEZ: RoadRestriction.BAN_LEFT,
    SignDetection.GIRISI_OLMAYAN_YOL: RoadRestriction.BAN_STRAIGHT,  # yaklasiklik - "girisi olmayan yol" duz devami yasaklar olarak yorumlanir
    SignDetection.SAGA_MECBURI_YON: RoadRestriction.ONLY_RIGHT,
    SignDetection.ILERDEN_SAGA_MECBURI_YON: RoadRestriction.ONLY_RIGHT,
    SignDetection.SOLA_MECBURI_YON: RoadRestriction.ONLY_LEFT,
    SignDetection.ILERDEN_SOLA_MECBURI_YON: RoadRestriction.ONLY_LEFT,
    SignDetection.ILERI_MECBURI_YON: RoadRestriction.ONLY_STRAIGHT,
}


class StateSignAction(StateController):
    state_id = SystemState.SIGN_ACTION

    def on_enter(self, ctx) -> None:
        det = ctx.last_sign_detection
        if det is not None and det.valid and det.sign_type in _PEDESTRIAN_LIGHT_TYPES:
            self._enter_pedestrian_light(ctx, det)
        else:
            self._enter_plain_sign(ctx, det)

    def on_exit(self, ctx) -> None:
        ctx.active_sign_detection = None
        ctx.sign_action_trigger = None
        ctx.sign_action_dwell_start_sec = None

    def tick(self, ctx) -> Optional[ControllerOutput]:
        self._maybe_upgrade_to_pedestrian_light(ctx)

        if ctx.sign_action_trigger == TRIGGER_PEDESTRIAN_LIGHT:
            return DirectOverrideOutput(stop=True)

        det = ctx.active_sign_detection
        if det is not None and det.sign_type == SignDetection.DUR:
            return self._tick_dur_stop_and_go(ctx)

        if det is not None and det.sign_type in _SIGN_TO_RESTRICTION:
            # junction_id bos = route_planner_node rotadaki bir sonraki kavsagi hedefler.
            return RoadRestrictionOutput(restriction=_SIGN_TO_RESTRICTION[det.sign_type])

        # No-op tabelalar (ILERI_VE_SAG/SOLA_MECBURI_YON, ADA_ETRAFINDA_DONUNUZ) ve rota/kisitla
        # ilgisiz diger PLAIN_SIGN kategorileri: aktif mudahale yok, mevcut gorevine devam
        # (check_transition asagida hemen cikisi tetikler).
        return None

    def _check_state_transition(self, ctx) -> Optional[int]:
        if ctx.sign_action_trigger == TRIGGER_PEDESTRIAN_LIGHT:
            det = ctx.active_sign_detection
            still_active = (
                det is not None
                and ctx.last_sign_detection is det
                and ctx.last_sign_detection.valid
            )
            if still_active:
                return None
            return self._resume_after_action(ctx)

        det = ctx.active_sign_detection
        if det is not None and det.sign_type == SignDetection.DUR:
            if self._dur_dwell_elapsed(ctx) >= ctx.node.get_parameter('sign_action_dur_dwell_sec').value:
                return self._resume_after_action(ctx)
            return None

        # Kenar-yasagi (RoadRestrictionOutput) yayinlayan ve no-op tabelalar: tek tikte islenip
        # hemen devam edilir - RoadRestriction'in kendisi asenkron (route_planner_node'un
        # /planning/route latched yayini + decision_node'un route_id mekanizmasi uzerinden).
        return self._resume_after_action(ctx)

    # --- yardimcilar -------------------------------------------------------------------

    def _enter_pedestrian_light(self, ctx, det) -> None:
        ctx.sign_action_trigger = TRIGGER_PEDESTRIAN_LIGHT
        ctx.active_sign_detection = det

    def _enter_plain_sign(self, ctx, det) -> None:
        ctx.sign_action_trigger = TRIGGER_PLAIN_SIGN
        ctx.active_sign_detection = det
        if det is not None and det.sign_type == SignDetection.DUR:
            ctx.sign_action_dwell_start_sec = _now_sec(ctx)

    def _maybe_upgrade_to_pedestrian_light(self, ctx) -> None:
        """Duz-tabela islemi surerken ic ice bir yaya/isik tetikleyicisi gelirse yukselt.

        Basitlestirme: onceki duz-tabela isi (orn. DUR'un dur-devam-et sayaci) yeniden baslar,
        kaldigi yerden devam etmez - guvenlik tarafinda hata payi birakir. Bkz. dosya basi not.
        """
        if ctx.sign_action_trigger != TRIGGER_PLAIN_SIGN:
            return
        det = ctx.last_sign_detection
        if (
            det is not None
            and det.valid
            and det.sign_type in _PEDESTRIAN_LIGHT_TYPES
            and det is not ctx.active_sign_detection
        ):
            self._enter_pedestrian_light(ctx, det)

    def _tick_dur_stop_and_go(self, ctx) -> ControllerOutput:
        if self._dur_dwell_elapsed(ctx) >= ctx.node.get_parameter('sign_action_dur_dwell_sec').value:
            return None
        return DirectOverrideOutput(stop=True)

    def _dur_dwell_elapsed(self, ctx) -> float:
        if ctx.sign_action_dwell_start_sec is None:
            return 0.0
        return _now_sec(ctx) - ctx.sign_action_dwell_start_sec

    def _resume_after_action(self, ctx) -> int:
        # Tespiti burada temizle - aksi halde ayni (artik islenmis) tespit, resume edilen durumda
        # (orn. NAVIGATING) sonsuza kadar ayni gecisi tekrar tetikler. Sadece kimlik hala isledigimiz
        # tespitle ayniysa temizle - yoksa SIGN_ACTION surerken gelen YENI bir tespiti silmis oluruz.
        if ctx.last_sign_detection is ctx.active_sign_detection:
            ctx.last_sign_detection = None
            ctx.last_sign_detection_stamp_sec = None

        if ctx.queued_sign_candidate is not None:
            ctx.last_sign_candidate = ctx.queued_sign_candidate
            ctx.queued_sign_candidate = None
            return SystemState.SIGN_DETECT

        ctx.last_sign_candidate = None
        ctx.last_sign_candidate_stamp_sec = None
        return ctx.previous_state_id if ctx.previous_state_id is not None else SystemState.NAVIGATING


def _now_sec(ctx) -> float:
    return ctx.node.get_clock().now().nanoseconds * 1e-9
