#!/usr/bin/env python3
"""rt_decision giris noktasi: abonelikler, StateController dongusu, /decision/system_state yayini
(NAV2_AUTONOMY_PLAN Feature 1, 1.5, 1.6).

Not (bkz. HANDOFF.md): nav2_msgs, ros-jazzy-navigation2 apt paketiyle gelir; bu dugum o paket
kurulana kadar action-client import'unda hata verir - bu beklenen bir durumdur, sessizce
gizlenmez.
"""
from __future__ import annotations

import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rt_msgs.msg import (
    RoadRestriction, RouteBlockage, RoutePlan, SignCandidate, SignDetection, SystemState, VehicleCmd)
from std_msgs.msg import Bool, Float32, String, UInt32

from rt_decision.decision_context import DecisionContext
from rt_decision.states.state_controller_base import (
    DirectOverrideOutput,
    NavGoalOutput,
    NavThroughPosesOutput,
    RoadRestrictionOutput,
    SpeedLimitOutput,
)
from rt_decision.states.state_emergency import StateEmergency
from rt_decision.states.state_finish import StateFinish
from rt_decision.states.state_manual import StateManual
from rt_decision.states.state_navigating import StateNavigating
from rt_decision.states.state_parking import StateParking
from rt_decision.states.state_sign_action import StateSignAction
from rt_decision.states.state_sign_detect import StateSignDetect
from rt_decision.states.state_start import StateStart
from rt_decision.states.state_wait_for_passenger import StateWaitForPassenger

_STATE_LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


def _pose_distance(a: PoseStamped, b: PoseStamped) -> float:
    return math.hypot(
        a.pose.position.x - b.pose.position.x,
        a.pose.position.y - b.pose.position.y)


def _route_signature(msg: RoutePlan):
    """Aynı kimlikli fakat farklı içerikli bir rotayı süreç yeniden başlatma çakışmasında ayırır."""
    return (
        msg.route_id,
        msg.waypoint_offset,
        msg.feasible,
        msg.error,
        tuple(
            (
                segment.end_type,
                segment.end_name,
                tuple(
                    (
                        pose.pose.position.x,
                        pose.pose.position.y,
                        pose.pose.orientation.z,
                        pose.pose.orientation.w,
                    )
                    for pose in segment.poses
                ),
            )
            for segment in msg.segments
        ),
    )


class DecisionNode(Node):
    def __init__(self):
        super().__init__('decision_node')
        self._declare_parameters()

        self.ctx = DecisionContext(node=self)
        self.states = {
            s.state_id: s
            for s in (
                StateStart(),
                StateNavigating(),
                StateSignDetect(),
                StateSignAction(),
                StateParking(),
                StateWaitForPassenger(),
                StateFinish(),
                StateManual(),
                StateEmergency(),
            )
        }
        self.current_state_id = SystemState.START
        self.states[self.current_state_id].on_enter(self.ctx)

        self._state_pub = self.create_publisher(SystemState, '/decision/system_state', _STATE_LATCHED_QOS)
        self._direct_override_pub = self.create_publisher(VehicleCmd, '/decision/direct_override', 10)
        self._speed_limit_pub = self.create_publisher(Float32, '/decision/speed_limit', 10)
        # DIKKAT: nav2'nin PlannerSelector/ControllerSelector BT dugumleri TRANSIENT_LOCAL
        # durability ile abone olur - duz (volatile) QoS ile yayinlanan secim mesajlari hic
        # ulasmaz ("requesting incompatible QoS ... DURABILITY"). _STATE_LATCHED_QOS ayni
        # deseni saglar.
        self._planner_selector_pub = self.create_publisher(String, '/planner_selector', _STATE_LATCHED_QOS)
        # nav2_autonomy.launch.py'nin kaydettiği özel BT'nin ControllerSelector düğümü bunu okur
        # (FollowPath/ParkingFollowPath arasında seçim yapar).
        self._controller_selector_pub = self.create_publisher(String, '/controller_selector', _STATE_LATCHED_QOS)
        # route_planner_node'un tamamlanan segment sayisini okumasi icin (reroute'ta servis
        # edilmis hedefleri atlamak icin - ROTA_PLANLAYICI_PLANI.md M3/M5).
        self._route_progress_pub = self.create_publisher(UInt32, '/planning/route_progress', _STATE_LATCHED_QOS)
        # SIGN_ACTION'in yasak-yon/mecburi-yon tespitlerini route_planner_node'a iletir (M6) -
        # her tespit ayri bir olay, latched OLMAMALI (route_planner_node zaten biriktirir).
        self._road_restriction_pub = self.create_publisher(RoadRestriction, '/planning/road_restriction', 10)
        self._route_blockage_pub = self.create_publisher(
            RouteBlockage, '/planning/route_blockage', 10)

        odometry_topic = str(self.get_parameter('odometry_topic').value)
        self.create_subscription(Odometry, odometry_topic, self._odom_cb, 10)
        # route_planner_node (ROTA_PLANLAYICI_PLANI.md M3) /mission/waypoints'i graf uzerinde
        # cozup TRANSIENT_LOCAL latched yayinlar; decision_node bundan once veya sonra baslamis
        # olabilir - _STATE_LATCHED_QOS ile ayni desen burada da kullanilir.
        self.create_subscription(RoutePlan, '/planning/route', self._route_cb, _STATE_LATCHED_QOS)
        self.create_subscription(SignCandidate, '/perception/sign_candidate', self._sign_candidate_cb, 10)
        self.create_subscription(SignDetection, '/perception/sign_classified', self._sign_detection_cb, 10)
        self.create_subscription(Bool, '/safety/estop', self._estop_cb, 10)
        self.create_subscription(Bool, '/decision/mode_request', self._mode_request_cb, 10)
        # parking_spot_detector_node henuz yazilmadi (Feature 5.5); topic sozlesmesi burada sabitlenir.
        self.create_subscription(PoseStamped, '/planning/parking_spot', self._parking_spot_cb, 10)

        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # NAVIGATING segment başına NavigateThroughPoses, PARKING ise NavigateToPose kullanır.
        self._nav_through_poses_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self._active_goal_handle = None
        self._active_goal_pose_key = None
        self._active_goal_pose = None
        self._active_planner_id = None
        self._last_route_signature = None
        # Her hedef gonderimine artan sira numarasi - IKI action client de bunu PAYLASIR: hedef-yaw
        # tazelemesi / reroute preemption'i ayni sunucuya yeni hedef gondererek eskisini bilerek
        # preempt eder (nav2'nin SimpleActionServer'i eski hedefi ABORTED/CANCELED ile kapatir).
        # Sira numarasi tutmazsa o sonuc/yanit YOK SAYILIR; yoksa kasitli preemption retry sayacini
        # artirip status'u IDLE'a cekerek hedef curnine yol acardi - iki client arasinda PAYLASILAN
        # tek sayac, PARKING sirasinda iptal edilmis bir through-poses sonucunun (ya da tam tersi)
        # status'u bozmamasini garanti eder.
        self._goal_send_seq = 0
        self._last_odom_stamp_sec = None
        # Yerel ilerleme bekcisi (bkz. _update_nav_progress_watchdog) - Nav2'nin kendi
        # progress_checker'indan bagimsiz, ayri takip edilen taban poz/zaman.
        self._progress_watchdog_baseline_pose = None
        self._progress_watchdog_baseline_time = None

        rate_hz = self.get_parameter('decision_rate_hz').value
        self.create_timer(1.0 / rate_hz, self._tick)

        self.get_logger().info('rt_decision decision_node baslatildi (START).')

    def _declare_parameters(self) -> None:
        self.declare_parameter('decision_rate_hz', 10.0)
        self.declare_parameter('odometry_topic', '/odometry/filtered')
        self.declare_parameter('sign_detect_speed_limit', 2.0)
        self.declare_parameter('sign_detect_failsafe_distance', 1.0)
        self.declare_parameter('sign_action_dur_dwell_sec', 3.0)
        self.declare_parameter('wait_for_passenger_dwell_sec', 10.0)
        self.declare_parameter('parking_spot_timeout_sec', 15.0)
        self.declare_parameter('nav_goal_max_retries', 3)
        # Nav2'nin kendi BT kurtarmaları tükendikten sonra aynı Dubins hedefini yinelemek yerine
        # rota grafına geçici kenar blokajı bildirilir. Park hedefleri genel retry sınırını kullanır.
        self.declare_parameter('nav_goal_reroute_after_failures', 1)
        # Önce bir graf reroute'u ve yeni Dubins denemesi yapılır. Reeds-Shepp ancak ikinci
        # Dubins hedefi de Nav2 kurtarmalarını tüketirse köşe-kurtarma seçeneği olur.
        self.declare_parameter('nav_reeds_shepp_after_reroutes', 1)
        # Reeds-Shepp de başarısızsa araç büyük olasılıkla footprint köşesi enflasyon bandında
        # kalacak şekilde duvara dönük durmuştur ("Start occupied"); hiçbir planlayıcı başlangıcı
        # kabul etmez. Az önce üzerinden geçilen şeride kısa, düz geri kaçış tek çıkıştır.
        self.declare_parameter('nav_unstick_reverse_speed', 0.4)
        self.declare_parameter('nav_unstick_reverse_duration_sec', 3.0)
        self.declare_parameter('nav_unstick_max_attempts', 2)
        self.declare_parameter('route_checkpoint_min_yaw_deg', 10.0)
        self.declare_parameter('route_checkpoint_max_spacing', 12.0)
        self.declare_parameter('route_turn_entry_setback', 12.0)
        self.declare_parameter('route_final_min_spacing', 8.0)
        self.declare_parameter('route_merge_via_segments', True)
        self.declare_parameter('route_corner_slowdown_distance', 12.0)
        self.declare_parameter('route_corner_max_speed', 1.2)
        self.declare_parameter('route_corner_exit_yaw_tolerance_deg', 15.0)
        self.declare_parameter('mission_goal_front_offset_m')
        self.declare_parameter('mission_goal_tolerance_m')
        self.declare_parameter('odometry_watchdog_timeout_sec', 1.0)
        # Nav2'nin kendi progress_checker'i (controller_server: movement_time_allowance=10.0,
        # required_movement_radius=0.5) BAZEN sessizce tetiklenmiyor: BT'nin periyodik
        # ComputePathThroughPoses/RateController replan dongusu, arac GERCEKTEN ilerlemese bile
        # controller_server'in ilerleme tabanini sifirlayabiliyor (canli gozlem, 2026-07-14 - duz
        # bir yol parcasinda arac (38.15, 12.7)'de donuk kalirken 200+ saniye boyunca hicbir
        # PATIENCE_EXCEEDED bildirilmedi, sadece "Passing new path to controller" tekrarlandi).
        # Bu iki parametre Nav2'nin kendi kontrolunden TAMAMEN bagimsiz, decision_node'un KENDI
        # poz/zaman takibiyle calisan bir yedek tanimlar - esik kasitli olarak Nav2'ninkinden
        # (10.0s) daha gevsek (15.0s) tutuldu: Nav2 kendi kontrolunu normal tetiklerse
        # (asil, beklenen yol) bu HIC devreye girmez; yalnizca Nav2'nin kendi kontrolu SESSIZCE
        # atlanirsa 5s'lik farkla bir ust sinir saglar. Tetiklendiginde MEVCUT hedefi iptal edip
        # _on_goal_finished_failure()'i cagirir - boylece reroute/REEDS_SHEPP_NAV/nav_unstick
        # zincirinin TAMAMI, Nav2'nin kendi bildirdigi bir basarisizlikmis gibi calisir.
        self.declare_parameter('nav_progress_watchdog_min_movement_m', 0.5)
        self.declare_parameter('nav_progress_watchdog_timeout_sec', 15.0)
        self.declare_parameter('sign_candidate_timeout_sec', 2.0)
        self.declare_parameter('sign_detection_timeout_sec', 2.0)

    # --- ana dongu ---------------------------------------------------------------------

    def _tick(self) -> None:
        self._update_perception_staleness()
        self._update_watchdog()
        self._update_nav_progress_watchdog()

        state = self.states[self.current_state_id]

        # tick() once (bu donguye ait cikti - orn. SIGN_ACTION'in senkron reroute hedefi
        # gonderilebilsin), check_transition() sonra - Feature 1.5'in soyut arayuzu cagri sirasini
        # belirtmiyor ama devletlerin coğu (SIGN_ACTION'in reroute/DUR-esigi gecisleri gibi) bu
        # sirayla dogru calisacak sekilde yazildi.
        output = state.tick(self.ctx)
        self._apply_output(output)

        if self.ctx.cancel_nav_goal_requested:
            self._cancel_active_nav_goal()
            self.ctx.cancel_nav_goal_requested = False
        if self.ctx.complete_nav_goal_requested:
            if (self.ctx.nav_goal_status != 'ACTIVE'
                    or self._complete_active_nav_goal()):
                self.ctx.complete_nav_goal_requested = False

        # segment_index degisimini (NAVIGATING'in VIA-ilerlemesi, WAIT_FOR_PASSENGER/PARKING'in
        # dwell/park-sonrasi ilerlemesi - hepsi ayni alanı yazar) genel olarak yakalayip
        # route_planner_node'a yayinlar (ROTA_PLANLAYICI_PLANI.md M5): reroute'ta zaten servis
        # edilmis hedefleri atlamak icin.
        prev_segment_index = self.ctx.segment_index
        next_id = state.check_transition(self.ctx)
        if self.ctx.segment_index != prev_segment_index:
            self._route_progress_pub.publish(UInt32(
                data=self.ctx.route_waypoint_offset + self.ctx.segment_index))
        if next_id is not None and next_id != self.current_state_id:
            state.on_exit(self.ctx)
            # previous_state_id sadece SIGN_DETECT/SIGN_ACTION'a GIRERKEN ve terk edilen durum
            # bizzat SIGN_DETECT/SIGN_ACTION DEGILSE guncellenir - yoksa SIGN_DETECT->SIGN_ACTION
            # ic gecisi, "gercek" calisma durumunun (NAVIGATING/PARKING/WAIT_FOR_PASSENGER) uzerine
            # yazar ve SIGN_ACTION bittiginde SIGN_DETECT'e donup ayni (artik islenmis) tespit
            # yuzunden sonsuz SIGN_DETECT<->SIGN_ACTION dongusune girer.
            _detour_states = (SystemState.SIGN_DETECT, SystemState.SIGN_ACTION)
            if next_id in _detour_states and self.current_state_id not in _detour_states:
                self.ctx.previous_state_id = self.current_state_id
            self.current_state_id = next_id
            self.states[self.current_state_id].on_enter(self.ctx)

        self._publish_state()

    def _apply_output(self, output) -> None:
        if isinstance(output, NavGoalOutput):
            self._maybe_send_nav_goal(output)
        elif isinstance(output, NavThroughPosesOutput):
            self._maybe_send_nav_through_poses_goal(output)
        elif isinstance(output, RoadRestrictionOutput):
            msg = RoadRestriction()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = (
                self.ctx.current_pose.header.frame_id if self.ctx.current_pose else 'map')
            msg.junction_id = output.junction_id
            msg.restriction = output.restriction
            self._road_restriction_pub.publish(msg)
        elif isinstance(output, DirectOverrideOutput):
            cmd = VehicleCmd()
            cmd.brake = 1.0 if output.stop else 0.0
            cmd.speed = 0.0 if output.stop else output.speed
            cmd.steering_angle = output.steering_angle
            cmd.emergency = self.current_state_id == SystemState.EMERGENCY
            self._direct_override_pub.publish(cmd)
        elif isinstance(output, SpeedLimitOutput):
            self._speed_limit_pub.publish(Float32(data=output.max_speed))
        # output is None: bu dongude override yok - drivetrain_node (Feature 3) staleness
        # watchdog'uyla bunu "aktif degil" olarak yorumlar (safety_node.cpp'deki mevcut kalipla ayni).

    def _publish_state(self) -> None:
        msg = SystemState()
        msg.state = self.current_state_id
        self._state_pub.publish(msg)

    # --- Nav2 action-client -------------------------------------------------------------

    def _maybe_send_nav_goal(self, output: NavGoalOutput) -> None:
        # Yonelim de anahtarin parcasi: hedef-yaw tazelemesi ayni x/y'ye farkli yaw'la yeni
        # hedef gonderir; yaw anahtarda olmazsa "ayni hedef zaten aktif" diye elenirdi.
        pose_key = (
            round(output.pose.pose.position.x, 3),
            round(output.pose.pose.position.y, 3),
            round(output.pose.pose.orientation.z, 3),
            round(output.pose.pose.orientation.w, 3),
            output.planner_id,
        )
        if self.ctx.nav_goal_status == 'ACTIVE' and pose_key == self._active_goal_pose_key:
            return  # ayni hedef zaten aktif

        if not self._nav_client.server_is_ready():
            return

        # planner_id (DUBIN/REEDS_SHEPP) secimi: nav2_autonomy.launch.py'nin kaydettigi ozel BT
        # (navigate_to_pose_robotaksi.xml) PlannerSelector dugumu kullanir; bu da calisirken
        # /planner_selector (std_msgs/String) topic'inden okur - NavigateToPose.Goal'in kendisinde
        # boyle bir alan yok (canli testle dogrulandi). Her hedeften once yayinlariz.
        selector_msg = String()
        selector_msg.data = output.planner_id
        self._planner_selector_pub.publish(selector_msg)

        # controller_id (FollowPath/ParkingFollowPath/NavFollowPath) secimi:
        controller_msg = String()
        if output.planner_id == 'REEDS_SHEPP':
            controller_msg.data = 'ParkingFollowPath'
        elif output.planner_id == 'REEDS_SHEPP_NAV':
            controller_msg.data = 'NavFollowPath'
        else:
            controller_msg.data = 'FollowPath'
        self._controller_selector_pub.publish(controller_msg)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = output.pose

        self._active_goal_pose_key = pose_key
        self._active_goal_pose = output.pose
        self._active_planner_id = output.planner_id
        self.ctx.nav_goal_status = 'ACTIVE'
        self._progress_watchdog_baseline_pose = self.ctx.current_pose
        self._progress_watchdog_baseline_time = self._now_sec()
        self._goal_send_seq += 1
        seq = self._goal_send_seq
        send_future = self._nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(lambda f: self._on_goal_response(f, seq))

    def _maybe_send_nav_through_poses_goal(self, output: NavThroughPosesOutput) -> None:
        # Dedup anahtari (route_id, segment_index, planner_id, len(poses)): NAVIGATING'in IDLE
        # dispatch'i her tick'te ayni segmentin kalan-poz dilimlemesini yeniden hesaplar - poz
        # sayisi degismedigi surece (arac henuz ilerlememis/ayni dilim) ayni hedefi TEKRAR
        # gondermeyiz (ROTA_PLANLAYICI_PLANI.md M5).
        pose_key = (self.ctx.route_id, self.ctx.segment_index, output.planner_id, len(output.poses))
        if self.ctx.nav_goal_status == 'ACTIVE' and pose_key == self._active_goal_pose_key:
            return  # ayni hedef zaten aktif

        if not self._nav_through_poses_client.server_is_ready():
            return

        selector_msg = String()
        selector_msg.data = output.planner_id
        self._planner_selector_pub.publish(selector_msg)

        controller_msg = String()
        controller_msg.data = (
            'NavFollowPath' if output.planner_id == 'REEDS_SHEPP_NAV' else 'FollowPath')
        self._controller_selector_pub.publish(controller_msg)

        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = output.poses

        self._active_goal_pose_key = pose_key
        # İlk kalan via başlangıçtaki ComputePathThroughPoses reddinde en anlamlı blokaj
        # konumudur; hareket başladıktan sonra action feedback'i bunu sıradaki via ile günceller.
        self._active_goal_pose = output.poses[0]
        self._active_planner_id = output.planner_id
        self.ctx.nav_goal_status = 'ACTIVE'
        self._progress_watchdog_baseline_pose = self.ctx.current_pose
        self._progress_watchdog_baseline_time = self._now_sec()
        self._goal_send_seq += 1
        seq = self._goal_send_seq
        pose_list = " ".join(
            f"({p.pose.position.x:.2f},{p.pose.position.y:.2f})" for p in output.poses)
        self.get_logger().info(
            f"NavigateThroughPoses gönderildi (seq={seq}, route_id={self.ctx.route_id}, "
            f"segment={self.ctx.segment_index}, planner={output.planner_id}): {pose_list}")
        send_future = self._nav_through_poses_client.send_goal_async(
            goal_msg, feedback_callback=lambda f: self._on_nav_feedback(f, seq, output.poses))
        send_future.add_done_callback(lambda f: self._on_goal_response(f, seq))

    def _on_nav_feedback(self, feedback_msg, seq: int, poses) -> None:
        if seq != self._goal_send_seq or not poses:
            return
        remaining_count = int(getattr(feedback_msg.feedback, 'number_of_poses_remaining', 0))
        if remaining_count <= 0:
            return
        next_index = max(0, min(len(poses) - remaining_count, len(poses) - 1))
        self._active_goal_pose = poses[next_index]

    def _preempt_active_goal(self) -> None:
        """Reroute (route_id degisimi) icin: aktif Nav2 hedefini iptal eder VE _goal_send_seq'i
        gecersiz kilar. cancel_nav_goal_requested/_cancel_active_nav_goal (MANUAL'in kullandigi
        genel yol) BUNU YAPMAZ - iptalin async CANCELED sonucu _on_goal_finished_failure()'i
        tetikleyip nav_goal_retry_count'u bosuna sisirirdi (reroute bir HATA degil, kasitli bir
        degisiklik - birkac RoadRestriction sonrasi retry limiti asilip FAILED_EXHAUSTED'e
        dusulmemeli). Sayaci burada ONCEDEN gecersiz kilmak, gecikmis CANCELED yanitinin
        (seq artik guncel degil) sessizce yok sayilmasini saglar - ayni "kasitli preemption"
        deseni hedef-yaw tazelemesinde kullanilan yontemle ayni."""
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None
        self._active_goal_pose_key = None
        self._active_goal_pose = None
        self._active_planner_id = None
        self._goal_send_seq += 1
        self.ctx.nav_goal_status = 'IDLE'

    def _on_goal_response(self, future, seq: int) -> None:
        if seq != self._goal_send_seq:
            # Bu gonderim daha yenisi tarafindan asildi (hedef-yaw tazelemesi): sunucu tek-hedefli,
            # eskisini kendisi sonlandiracak - kabul edilmis olsa bile sonucunu takip etme.
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            # Action sunucusunun isteği kabul etmemesi costmap/rota blokajı kanıtı değildir.
            self.get_logger().error(f"Nav2 hedefi kabul edilmedi (seq={seq}).")
            self._on_goal_finished_failure(allow_route_blockage=False)
            return
        self._active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self._on_goal_result(f, seq))

    def _on_goal_result(self, future, seq: int) -> None:
        if seq != self._goal_send_seq:
            # Kasitli preemption'in (hedef-yaw tazelemesi) ABORTED sonucu - basarisizlik degil.
            return
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Nav2 hedefi başarılı (seq={seq}).")
            self.ctx.nav_goal_status = 'SUCCEEDED'
            self.ctx.nav_goal_retry_count = 0
            self.ctx.nav_reroute_attempt_count = 0
            self.ctx.nav_use_reeds_shepp_recovery = False
            self.ctx.nav_unstick_attempt_count = 0
            self._active_goal_handle = None
            self._active_goal_pose_key = None
            self._active_goal_pose = None
            self._active_planner_id = None
        else:
            nav_result = getattr(result, 'result', None)
            error_code = int(getattr(nav_result, 'error_code', 0))
            error_msg = str(getattr(nav_result, 'error_msg', ''))
            self.get_logger().warn(
                f"Nav2 hedefi başarısız (seq={seq}, status={result.status}, "
                f"kod={error_code}, hata={error_msg!r}).")
            self._on_goal_finished_failure(error_code=error_code, error_msg=error_msg)

    def _on_goal_finished_failure(self, error_code: int = 0, error_msg: str = '',
                                  allow_route_blockage: bool = True) -> None:
        max_retries = self.get_parameter('nav_goal_max_retries').value
        self.ctx.nav_goal_retry_count += 1
        failed_pose = self._active_goal_pose
        failed_planner = self._active_planner_id
        self._active_goal_handle = None
        self._active_goal_pose_key = None
        self._active_goal_pose = None
        self._active_planner_id = None
        if failed_planner == 'REEDS_SHEPP_NAV':
            # BT kendi costmap temizleme/yeniden deneme döngüsünü zaten tüketmiştir. Reeds-Shepp
            # dahil hiçbir planlayıcının başlangıcı kabul etmemesi, aracın kendi footprint'inin
            # enflasyon bandında olduğunun işaretidir - planlayıcı çeşitlemek değil, az önce
            # üzerinden geçilen şeride sınırlı düz geri kaçış gerekir. Kaçış da tükenirse
            # güvenli durulur (operatör MANUAL ile müdahale eder).
            self.ctx.nav_use_reeds_shepp_recovery = False
            max_unstick = self.get_parameter('nav_unstick_max_attempts').value
            if (self.current_state_id == SystemState.NAVIGATING
                    and self.ctx.nav_unstick_attempt_count < max_unstick):
                self.ctx.nav_unstick_attempt_count += 1
                duration = self.get_parameter('nav_unstick_reverse_duration_sec').value
                self.ctx.nav_unstick_until_sec = self._now_sec() + duration
                self.ctx.nav_goal_status = 'UNSTICK_REVERSE'
                self.get_logger().warn(
                    f"Planlayıcı başlangıç pozunu reddediyor; düz geri kaçış "
                    f"{self.ctx.nav_unstick_attempt_count}/{max_unstick} başlatıldı "
                    f"({duration:.1f}s).")
                return
            self.ctx.nav_goal_status = 'FAILED_EXHAUSTED'
            self.get_logger().error(
                "REEDS_SHEPP_NAV köşe kurtarması başarısız; otomatik seyir durduruldu.")
            return
        reroute_after = self.get_parameter('nav_goal_reroute_after_failures').value
        if (allow_route_blockage
                and self.current_state_id == SystemState.NAVIGATING
                and failed_planner == 'DUBIN'
                and failed_pose is not None
                and self.ctx.nav_goal_retry_count >= reroute_after):
            reeds_shepp_after = self.get_parameter(
                'nav_reeds_shepp_after_reroutes').value
            if self.ctx.nav_reroute_attempt_count >= reeds_shepp_after:
                self.ctx.nav_use_reeds_shepp_recovery = True
                self.ctx.nav_goal_status = 'IDLE'
                self.get_logger().warn(
                    "Graf reroute'u sonrası Dubins de başarısız; köşe kurtarması için "
                    "REEDS_SHEPP_NAV bir kez etkinleştirildi.")
                return
            blockage = RouteBlockage()
            blockage.header.stamp = self.get_clock().now().to_msg()
            blockage.header.frame_id = failed_pose.header.frame_id
            blockage.route_id = self.ctx.route_id
            blockage.failed_goal = failed_pose
            blockage.nav_error_code = error_code
            blockage.nav_error_msg = error_msg
            self._route_blockage_pub.publish(blockage)
            self.ctx.nav_reroute_attempt_count += 1
            self.ctx.nav_goal_status = 'WAITING_REROUTE'
            self.get_logger().warn(
                f"Dubins hedefi başarısız; rota blokajı bildirildi "
                f"(route_id={self.ctx.route_id}, kod={error_code}, hata={error_msg!r}).")
            return
        if self.ctx.nav_goal_retry_count > max_retries:
            self.ctx.nav_goal_status = 'FAILED_EXHAUSTED'
            self.get_logger().error(
                f"Nav2 hedefi {max_retries} yeniden denemeden sonra da başarısız; "
                "otomatik seyir durduruldu (FAILED_EXHAUSTED).")
        else:
            # IDLE'a don: mevcut durumun tick()'i bir sonraki dongude ayni/yeni hedefi
            # (PARKING icin cached_parking_pose korunarak - "asla yeniden spot tespiti yapma") tekrar gonderir.
            self.ctx.nav_goal_status = 'IDLE'
            self.get_logger().warn(
                f"Nav2 hedefi yeniden denenecek "
                f"({self.ctx.nav_goal_retry_count}/{max_retries}).")

    def _cancel_active_nav_goal(self) -> None:
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None
        self._active_goal_pose_key = None
        self._active_goal_pose = None
        self._active_planner_id = None

    def _complete_active_nav_goal(self) -> bool:
        """Ön uç görev noktasına vardığında action'ı hata üretmeden kasıtlı olarak kapatır."""
        if self.ctx.nav_goal_status != 'ACTIVE' or self._active_goal_handle is None:
            return False

        self._active_goal_handle.cancel_goal_async()
        # Geç gelen CANCELED sonucunun başarısızlık/reroute zincirini tetiklemesini önler.
        self._goal_send_seq += 1
        self._active_goal_handle = None
        self._active_goal_pose_key = None
        self._active_goal_pose = None
        self._active_planner_id = None
        self._progress_watchdog_baseline_pose = None
        self._progress_watchdog_baseline_time = None
        self.ctx.nav_goal_status = 'SUCCEEDED'
        self.ctx.nav_goal_retry_count = 0
        self.ctx.nav_reroute_attempt_count = 0
        self.ctx.nav_use_reeds_shepp_recovery = False
        self.ctx.nav_unstick_attempt_count = 0
        self.get_logger().info(
            "Görev koordinatına araç ön ucu ulaştı; kalan Nav2 döngüsü iptal edildi.")
        return True

    def _update_nav_progress_watchdog(self) -> None:
        """Nav2'nin kendi progress_checker'indan BAGIMSIZ yedek - bkz. parametre yorumu
        (nav_progress_watchdog_*). Aktif hedef yokken veya odom henuz gelmemisken pasif kalir;
        araç taban pozdan yeterince uzaklasinca taban pozu/zamani tazeler (Nav2'nin kendi
        SimpleProgressChecker mantigiyla ayni sekil, ama tamamen ayri takip edilir)."""
        if self.ctx.nav_goal_status != 'ACTIVE':
            self._progress_watchdog_baseline_pose = None
            self._progress_watchdog_baseline_time = None
            return
        if self.ctx.current_pose is None:
            return
        now = self._now_sec()
        if self._progress_watchdog_baseline_pose is None:
            self._progress_watchdog_baseline_pose = self.ctx.current_pose
            self._progress_watchdog_baseline_time = now
            return
        min_movement = self.get_parameter('nav_progress_watchdog_min_movement_m').value
        if _pose_distance(self.ctx.current_pose, self._progress_watchdog_baseline_pose) >= min_movement:
            self._progress_watchdog_baseline_pose = self.ctx.current_pose
            self._progress_watchdog_baseline_time = now
            return
        timeout_sec = self.get_parameter('nav_progress_watchdog_timeout_sec').value
        if now - self._progress_watchdog_baseline_time <= timeout_sec:
            return
        self.get_logger().warn(
            f"Yerel ilerleme bekçisi: aktif Nav2 hedefi {timeout_sec:.1f}s içinde "
            f"{min_movement:.2f}m'den az ilerledi (Nav2'nin kendi PATIENCE_EXCEEDED kontrolü "
            "tetiklenmedi); hedef manuel iptal ediliyor.")
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
        # Bekleyen (gec gelecek) CANCELED/ABORTED sonucunu gecersiz kil - _preempt_active_goal
        # ile ayni desen, asagidaki _on_goal_finished_failure cagrisinin IKI KEZ islenmesini onler.
        self._goal_send_seq += 1
        self._progress_watchdog_baseline_pose = None
        self._progress_watchdog_baseline_time = None
        self._on_goal_finished_failure(
            error_code=800, error_msg='ilerleme yok (yerel bekçi zaman aşımı)')

    # --- abonelik geri cagirimlari --------------------------------------------------------

    def _odom_cb(self, msg: Odometry) -> None:
        self._last_odom_stamp_sec = self._now_sec()
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.ctx.current_pose = pose

    def _route_cb(self, msg: RoutePlan) -> None:
        signature = _route_signature(msg)
        if signature == self._last_route_signature:
            return  # aynı rota tekrar geldi (latched geç-katılım) - yeniden işleme gerek yok
        self._last_route_signature = signature
        # route_id degisti (ilk cozum ya da reroute): aktif hedefi kasitli-preemption olarak
        # iptal et (nav_goal_retry_count'u BOZMADAN - bkz. _preempt_active_goal), segmentleri
        # yukle, segment_index=0'a don ve bunu route_planner_node'a hemen bildir.
        was_waiting_reroute = self.ctx.nav_goal_status == 'WAITING_REROUTE'
        self._preempt_active_goal()
        self.ctx.route_id = msg.route_id
        self.ctx.route_waypoint_offset = msg.waypoint_offset
        self.ctx.route_feasible = msg.feasible
        self.ctx.route_segments = list(msg.segments)
        self.ctx.segment_index = 0
        self.ctx.segment_just_completed = False
        self.ctx.complete_nav_goal_requested = False
        self.ctx.nav_segment_span = 1
        self.ctx.nav_goal_retry_count = 0
        self.ctx.nav_use_reeds_shepp_recovery = False
        if not was_waiting_reroute:
            self.ctx.nav_reroute_attempt_count = 0
            # Sıkışma-episodu içindeki reroute'lar kaçış hakkını tazelemez; yalnız bağımsız
            # yeni rota (örn. RoadRestriction) tazeler - aksi halde kaçış->reroute->kaçış
            # döngüsü sınırsız sürerdi.
            self.ctx.nav_unstick_attempt_count = 0
        self._route_progress_pub.publish(UInt32(data=msg.waypoint_offset))
        if not msg.feasible:
            self.get_logger().error(f"/planning/route: ULASILAMAZ (route_id={msg.route_id}): {msg.error}")

    def _sign_candidate_cb(self, msg: SignCandidate) -> None:
        if self.current_state_id == SystemState.SIGN_ACTION:
            # Feature 1.6: "queued, not dropped" - mevcut aksiyon bitince SIGN_DETECT'e donulur.
            self.ctx.queued_sign_candidate = msg
        else:
            self.ctx.last_sign_candidate = msg
        self.ctx.last_sign_candidate_stamp_sec = self._now_sec()

    def _sign_detection_cb(self, msg: SignDetection) -> None:
        self.ctx.last_sign_detection = msg
        self.ctx.last_sign_detection_stamp_sec = self._now_sec()

    def _estop_cb(self, msg: Bool) -> None:
        self.ctx.estop_active = msg.data

    def _mode_request_cb(self, msg: Bool) -> None:
        self.ctx.mode_request_manual = msg.data

    def _parking_spot_cb(self, msg: PoseStamped) -> None:
        self.ctx.detected_parking_pose = msg

    # --- watchdog / staleness -------------------------------------------------------------

    def _update_perception_staleness(self) -> None:
        now = self._now_sec()
        cand_timeout = self.get_parameter('sign_candidate_timeout_sec').value
        det_timeout = self.get_parameter('sign_detection_timeout_sec').value

        if self.ctx.last_sign_candidate_stamp_sec is not None and now - self.ctx.last_sign_candidate_stamp_sec > cand_timeout:
            self.ctx.last_sign_candidate = None
            self.ctx.last_sign_candidate_stamp_sec = None

        if self.ctx.last_sign_detection_stamp_sec is not None and now - self.ctx.last_sign_detection_stamp_sec > det_timeout:
            self.ctx.last_sign_detection = None
            self.ctx.last_sign_detection_stamp_sec = None

    def _update_watchdog(self) -> None:
        now = self._now_sec()
        odom_timeout = self.get_parameter('odometry_watchdog_timeout_sec').value
        self.ctx.odometry_fresh = (
            self._last_odom_stamp_sec is not None and now - self._last_odom_stamp_sec <= odom_timeout
        )
        # START'ta her iki action sunucusu da hazır olmalıdır; seyir ve park farklı client kullanır.
        self.ctx.nav2_server_ready = (
            self._nav_client.server_is_ready() and self._nav_through_poses_client.server_is_ready()
        )

        # GPS/IMU/lidar bayatligi asil olarak rt_localization'in kendi watchdog'una (Feature 5)
        # aittir; burada sadece odom tazeligini ic hata sayiyoruz - START'ta degil (Feature 1.6:
        # "GPS never acquires a fix: stay in START indefinitely... not EMERGENCY").
        self.ctx.watchdog_fault = self.current_state_id != SystemState.START and not self.ctx.odometry_fresh

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = DecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
