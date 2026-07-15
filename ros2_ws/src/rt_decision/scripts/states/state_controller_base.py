"""StateController soyut temeli + tick() ciktisi ic-durum turleri (NAV2_AUTONOMY_PLAN Feature 1.5).

check_transition() somut (template method) tanimlanir: her cagrida once Feature 1'in durumdan
bagimsiz oncelik kurallarini (EMERGENCY, yaya/isik SIGN_ACTION, MANUAL) kontrol eder, sonra alt
sinifin _check_state_transition()'ina duser. Bu, 9 durumun her birine ayni oncelik kontrolunu
kopyalamak yerine tek yerden yonetir.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional, TYPE_CHECKING

from geometry_msgs.msg import PoseStamped
from rt_msgs.msg import SignDetection, SystemState

if TYPE_CHECKING:
    from rt_decision.decision_context import DecisionContext

# SIGN_ACTION'i baslatabilen iki alt-tetikleyici (Feature 1'deki "key nuance").
TRIGGER_PEDESTRIAN_LIGHT = 'PEDESTRIAN_LIGHT'
TRIGGER_PLAIN_SIGN = 'PLAIN_SIGN'

_PEDESTRIAN_LIGHT_SIGN_TYPES = (SignDetection.PEDESTRIAN, SignDetection.RED_LIGHT)

# Bu durumlarda iken pedestrian/light bile MANUAL/EMERGENCY'yi bastiramaz; SIGN_ACTION zaten
# kendisiyse tekrar "transition" tetiklemeye gerek yok (state_sign_action.py kendi tick()'inde
# yukseltmeyi ele alir).
_PEDESTRIAN_LIGHT_EXEMPT_STATES = (SystemState.MANUAL, SystemState.EMERGENCY, SystemState.SIGN_ACTION)


class ControllerOutput(ABC):
    """tick()'in uretebilecegi uc ayri komut turunun ortak temeli (Feature 1.5)."""


@dataclass
class NavGoalOutput(ControllerOutput):
    """Nav2'ye yeni bir gorev hedefi gonder. planner_id: 'DUBIN' | 'REEDS_SHEPP'."""
    pose: PoseStamped
    planner_id: str = 'DUBIN'


@dataclass
class NavThroughPosesOutput(ControllerOutput):
    """Nav2'ye NavigateThroughPoses hedefi gonder (ROTA_PLANLAYICI_PLANI.md M5) - route_planner_node'un
    cozdugu bir RouteSegment'in (kalan) pozlari, olduğu gibi NavigateThroughPoses.Goal.poses'a gecer."""
    poses: List[PoseStamped] = field(default_factory=list)
    planner_id: str = 'DUBIN'


@dataclass
class DirectOverrideOutput(ControllerOutput):
    """Nav2'yi atlayip drivetrain_node'a dogrudan komut ver (EMERGENCY / yaya-isik / dur-bekle)."""
    stop: bool = True
    steering_angle: float = 0.0
    speed: float = 0.0


@dataclass
class SpeedLimitOutput(ControllerOutput):
    """Nav2/nav2_translation_node komutunu degistirmeden ust hiz siniri uygular (SIGN_DETECT)."""
    max_speed: float = 0.0


@dataclass
class RoadRestrictionOutput(ControllerOutput):
    """/planning/road_restriction yayınla (ROTA_PLANLAYICI_PLANI.md M6) - route_planner_node bunu
    kenar-yasagina cevirip asenkron yeniden cozer (senkron degil, SIGN_ACTION sonucunu beklemez).
    junction_id bos ise route_planner_node rotadaki bir sonraki kavsagi hedefler. restriction:
    RoadRestriction.BAN_LEFT/BAN_RIGHT/BAN_STRAIGHT/ONLY_LEFT/ONLY_RIGHT/ONLY_STRAIGHT."""
    restriction: int
    junction_id: str = ''


class StateController(ABC):
    """Her SystemState degeri icin bir alt sinif; ortak soyut arayuz (Feature 1.5)."""

    state_id: int
    # MANUAL preemption'ina tabi mi? (MANUAL'in kendisi ve EMERGENCY haric hepsi True olmali)
    manual_preemptable: bool = True

    def on_enter(self, ctx: 'DecisionContext') -> None:
        return None

    def on_exit(self, ctx: 'DecisionContext') -> None:
        return None

    @abstractmethod
    def tick(self, ctx: 'DecisionContext') -> Optional[ControllerOutput]:
        ...

    def check_transition(self, ctx: 'DecisionContext') -> Optional[int]:
        universal = self._check_universal_preemption(ctx)
        if universal is not None:
            return universal
        return self._check_state_transition(ctx)

    @abstractmethod
    def _check_state_transition(self, ctx: 'DecisionContext') -> Optional[int]:
        ...

    def _check_universal_preemption(self, ctx: 'DecisionContext') -> Optional[int]:
        if self.state_id == SystemState.EMERGENCY:
            return None  # kendi _check_state_transition'inda ele alinir

        if ctx.estop_active or ctx.watchdog_fault:
            return SystemState.EMERGENCY

        if self.state_id not in _PEDESTRIAN_LIGHT_EXEMPT_STATES and _has_fresh_pedestrian_light(ctx):
            return SystemState.SIGN_ACTION

        if self.manual_preemptable and ctx.mode_request_manual and self.state_id != SystemState.MANUAL:
            return SystemState.MANUAL

        return None


def _has_fresh_pedestrian_light(ctx: 'DecisionContext') -> bool:
    det = ctx.last_sign_detection
    return bool(
        det is not None
        and det.valid
        and det.sign_type in _PEDESTRIAN_LIGHT_SIGN_TYPES
        and det is not ctx.active_sign_detection
    )
