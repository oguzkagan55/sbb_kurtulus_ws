"""DecisionContext: tum StateController'larin paylastigi ortak veri demeti (Feature 1.5).

decision_node.py tarafindan tek bir ornek olarak olusturulur; abonelik geri cagirimlari burayi
gunceller, durum siniflari (states/*.py) burayi okuyup gerektiginde onbellek alanlarini yazar.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, List, Optional

from geometry_msgs.msg import PoseStamped
from rt_msgs.msg import RouteSegment, SignCandidate, SignDetection


@dataclass
class DecisionContext:
    # decision_node.py Node'u: parametre/saat/logger erisimi icin (durum siniflarinin I/O yapmasi
    # icin degil - sadece get_parameter/get_clock/get_logger gibi salt-okunur erisimler icin).
    node: Any = None

    # --- Konum / gorev (rt_planning/route_planner_node, rt_msgs/RoutePlan - ROTA_PLANLAYICI_PLANI.md
    # M5; eski duz List[Point]+mission_index modeli yerine graf-cozumlu tipli segmentler) ---
    current_pose: Optional[PoseStamped] = None
    odometry_fresh: bool = False
    route_segments: List[RouteSegment] = field(default_factory=list)
    segment_index: int = 0
    route_id: int = 0
    route_waypoint_offset: int = 0
    route_feasible: bool = False
    # NAVIGATING'in tick()'te yaptigi SUCCEEDED->IDLE gecisi ile check_transition()'in ayni
    # tamamlanma olayini islemesi gerektigini ayirt etmek icin (aksi halde IDLE +
    # current_segment().end_type kontrolu, henuz hic hedef gonderilmemisken de yanlislikla
    # PARKING/WAIT_FOR_PASSENGER'a gecerdi - bkz. state_navigating.py).
    segment_just_completed: bool = False
    # Bir NavigateThroughPoses action'ında birleştirilen ardışık VIA segmentlerinin sayısı.
    nav_segment_span: int = 1

    # --- Algi: tabela/yaya/isik (rt_perception, iki asamali protokol - Feature 2) ---
    last_sign_candidate: Optional[SignCandidate] = None
    last_sign_candidate_stamp_sec: Optional[float] = None
    last_sign_detection: Optional[SignDetection] = None
    last_sign_detection_stamp_sec: Optional[float] = None
    # SIGN_ACTION su an hangi SignDetection'i isliyor (yeni gelenle karsilastirmak icin identity)
    active_sign_detection: Optional[SignDetection] = None
    # SIGN_ACTION icindeyken gelen ve isleme alinmayi bekleyen bir sonraki aday (Feature 1.6:
    # "queued, not dropped - re-enters SIGN_DETECT for the queued candidate once the action
    # completes"). Siniflandirmalar icin ayrica kuyruklamaya gerek yok: SIGN_ACTION cikisinda
    # active_sign_detection temizlenince, hedeflenen sonraki durumun (genelde NAVIGATING) kendi
    # check_transition'i ctx.last_sign_detection'i zaten taze bir tetikleyici olarak gorup tepki verir.
    queued_sign_candidate: Optional[SignCandidate] = None
    sign_action_trigger: Optional[str] = None  # TRIGGER_PEDESTRIAN_LIGHT | TRIGGER_PLAIN_SIGN
    # SIGN_ACTION duz-tabela islemi (DUR dur-devam-et) sirasinda, ic ice bir yaya/isik tetikleyicisi
    # gelirse duz-tabela onbellegi (ayri tutulur ki WAIT_FOR_PASSENGER'in dwell alanlariyla karismasin)
    sign_action_dwell_start_sec: Optional[float] = None

    # --- Guvenlik / operator ---
    estop_active: bool = False
    # GPS/IMU/lidar veya SystemState'in kendisi bayatladiginda ya da kurtarilamaz bir ic hata
    # olustugunda decision_node.py'nin watchdog'u bunu isaretler (Feature 1: EMERGENCY tetigi
    # estop_active ile OR'lanir - "first one wins, no special-case handling needed").
    watchdog_fault: bool = False
    mode_request_manual: bool = False
    # MANUAL on_enter'i tarafindan isaretlenir; decision_node.py bir sonraki dongude action
    # client uzerinden gercek iptali yapar (I/O sadece dugumde, state siniflarinda degil).
    cancel_nav_goal_requested: bool = False
    # Görev koordinatı araç merkezini değil ön uç noktasını tarif eder. NAVIGATING bu nokta
    # toleransa girdiğinde aktif action'ın kasıtlı olarak tamamlanmasını düğümden ister.
    complete_nav_goal_requested: bool = False
    # --- Nav2 gorev takibi (decision_node.py'nin action-client callback'leri yazar) ---
    # nav_goal_retry_count: decision_node.py'nin genel ABORTED-yeniden-dene sayaci (Feature 1.6
    # "Shared maneuver failed fallback" - NAVIGATING ve PARKING arasinda ortak, duruma ozel degil).
    # WAITING_REROUTE: başarısız Dubins kenarı route_planner_node tarafından yeniden çözülüyor.
    # UNSTICK_REVERSE: planlayıcı aracın kendi başlangıç pozunu reddediyor ("Start occupied" -
    # footprint köşesi yol kenarı enflasyon bandında); sınırlı düz geri kaçış sürülüyor.
    nav_goal_status: str = 'IDLE'  # IDLE | ACTIVE | SUCCEEDED | WAITING_REROUTE | UNSTICK_REVERSE | FAILED_EXHAUSTED
    nav_goal_retry_count: int = 0
    # Seyirde Reeds-Shepp yalnızca Dubins -> graf reroute -> Dubins zinciri de tükendiğinde
    # köşeden kurtulma amacıyla etkinleşir; normal rota hedeflerine taşınmaz.
    nav_reroute_attempt_count: int = 0
    nav_use_reeds_shepp_recovery: bool = False
    # Geri kaçış yalnızca RS kurtarması da başarısız olunca ve sınırlı sayıda denenir - araç
    # duvara sıkıştıysa hiçbir planlayıcı başlangıcı kabul etmez, tek çıkış fiziksel geri çekilme.
    nav_unstick_attempt_count: int = 0
    nav_unstick_until_sec: Optional[float] = None
    nav2_server_ready: bool = False
    # PARKING'e ozel: park yeri algilanmayi bekleme zaman-asimi baslangici (Nav2 hedef basarisizligindan ayri).
    parking_spot_wait_start_sec: Optional[float] = None

    # --- PARKING / WAIT_FOR_PASSENGER onbellekleri (Feature 1.6) ---
    # parking_spot_detector_node'un (Feature 5.5, henuz yazilmadi) /planning/parking_spot
    # yayinindan gelen en guncel aday - PARKING durumu bunu bir kez okuyup cached_parking_pose'a donar.
    detected_parking_pose: Optional[PoseStamped] = None
    cached_parking_pose: Optional[PoseStamped] = None
    dwell_timer_start_sec: Optional[float] = None
    dwell_timer_elapsed_sec: float = 0.0

    # --- Genel FSM defteri: bir onceki state (SIGN_DETECT/SIGN_ACTION donusu icin, driver yazar) ---
    previous_state_id: Optional[int] = None

    def current_segment(self) -> Optional[RouteSegment]:
        if self.segment_index < len(self.route_segments):
            return self.route_segments[self.segment_index]
        return None

    def is_last_segment(self) -> bool:
        return self.segment_index >= len(self.route_segments) - 1
