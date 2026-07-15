"""NAVIGATING durumu: graf rotasını kesintisiz NavigateThroughPoses ile izler.

Grafın dönüş pozları ve seyrek düz-şerit ankrajları tek bir global yolun ara kısıtlarıdır.
Ankraj aralığı hareketli engel çevresinde manevraya izin verirken şerit değişimini son metreye
bırakmayacak kadar kısadır. Son poz, kullanıcının kesin görev hedefidir.
"""
from __future__ import annotations

import math
from typing import List, Optional

from geometry_msgs.msg import PoseStamped
from rt_msgs.msg import RouteSegment, SignDetection, SystemState

from rt_decision.states.state_controller_base import (
    ControllerOutput,
    DirectOverrideOutput,
    NavThroughPosesOutput,
    SpeedLimitOutput,
    StateController,
)

_PARK_ENTRY_SIGNS = (SignDetection.PARK_YERI,)
_STOP_ENTRY_SIGNS = (SignDetection.DURAK,)


class StateNavigating(StateController):
    state_id = SystemState.NAVIGATING

    def on_enter(self, ctx) -> None:
        ctx.nav_goal_retry_count = 0

    def tick(self, ctx) -> Optional[ControllerOutput]:
        merge_via_segments = ctx.node.get_parameter('route_merge_via_segments').value
        segments = _continuous_segments(
            ctx.route_segments, ctx.segment_index, merge_via_segments)
        segment = segments[0] if segments else None
        final_min_spacing = ctx.node.get_parameter('route_final_min_spacing').value
        min_yaw_change = math.radians(
            ctx.node.get_parameter('route_checkpoint_min_yaw_deg').value)
        max_anchor_spacing = ctx.node.get_parameter(
            'route_checkpoint_max_spacing').value
        turn_entry_setback = ctx.node.get_parameter(
            'route_turn_entry_setback').value
        segment_poses = [pose for item in segments for pose in item.poses]
        checkpoints = []
        for item in segments:
            checkpoints.extend(_essential_poses(
                list(item.poses), final_min_spacing, min_yaw_change,
                max_anchor_spacing, turn_entry_setback))
        if ctx.nav_goal_status == 'FAILED_EXHAUSTED':
            # Paylasilan "manevra basarisiz" fallback: NAVIGATING'te kal, sabit dur, operator MANUAL ile mudahale etsin.
            return DirectOverrideOutput(stop=True)

        if not ctx.route_feasible:
            # route_planner_node ulasilamaz rota bildirdi (RoutePlan.feasible=false) - dogaclama
            # hedef YOK, arac durur (ROTA_PLANLAYICI_PLANI.md M3/M5 sozlesmesi).
            return DirectOverrideOutput(stop=True)

        if ctx.nav_goal_status == 'UNSTICK_REVERSE':
            # Planlayici aracin kendi baslangic pozunu reddediyor (footprint kosesi yol kenari
            # enflasyon bandinda). Az once uzerinden gecilen serit bos oldugundan kisa, duz geri
            # kacis guvenlidir; sure dolunca IDLE'a donulup Dubins yeniden denenir.
            now = ctx.node.get_clock().now().nanoseconds * 1e-9
            if ctx.nav_unstick_until_sec is not None and now < ctx.nav_unstick_until_sec:
                reverse_speed = -abs(ctx.node.get_parameter('nav_unstick_reverse_speed').value)
                return DirectOverrideOutput(stop=False, speed=reverse_speed, steering_angle=0.0)
            ctx.nav_unstick_until_sec = None
            ctx.nav_goal_status = 'IDLE'
            return DirectOverrideOutput(stop=True)

        if ctx.nav_goal_status == 'SUCCEEDED':
            ctx.nav_goal_status = 'IDLE'
            ctx.segment_just_completed = True
            return None

        if ctx.nav_goal_status == 'IDLE':
            if segment is None or ctx.current_pose is None or not checkpoints:
                return None
            remaining = _remaining_poses(checkpoints, ctx.current_pose)
            planner_id = 'REEDS_SHEPP_NAV' if ctx.nav_use_reeds_shepp_recovery else 'DUBIN'
            ctx.nav_segment_span = len(segments)
            return NavThroughPosesOutput(poses=remaining, planner_id=planner_id)

        if ctx.nav_goal_status == 'ACTIVE' and ctx.current_pose is not None:
            if _mission_finish_reached(
                    segment, ctx.current_pose, ctx.is_last_segment(),
                    ctx.node.get_parameter('mission_goal_front_offset_m').value,
                    ctx.node.get_parameter('mission_goal_tolerance_m').value):
                ctx.complete_nav_goal_requested = True
                return DirectOverrideOutput(stop=True)

            turn_pairs = _turn_pairs(segment_poses, min_yaw_change)
            exit_yaw_tolerance = math.radians(ctx.node.get_parameter(
                'route_corner_exit_yaw_tolerance_deg').value)
            turn_distance = _upcoming_turn_distance(
                turn_pairs, ctx.current_pose, exit_yaw_tolerance)
            slowdown_distance = ctx.node.get_parameter(
                'route_corner_slowdown_distance').value
            if turn_distance is not None and turn_distance <= slowdown_distance:
                return SpeedLimitOutput(max_speed=ctx.node.get_parameter(
                    'route_corner_max_speed').value)

        return None

    def _check_state_transition(self, ctx) -> Optional[int]:
        # Tabela-tetikli gecisler YEDEK tetikleyici olarak kalir (sign algisi henuz kavsak-dogru
        # graf-yasaklarindan bagimsiz calisiyor - ROTA_PLANLAYICI_PLANI.md M6'ya kadar).
        det = ctx.last_sign_detection
        if det is not None and det.valid and det is not ctx.active_sign_detection:
            if det.sign_type in _PARK_ENTRY_SIGNS:
                _consume_sign(ctx)
                return SystemState.PARKING
            if det.sign_type in _STOP_ENTRY_SIGNS:
                _consume_sign(ctx)
                return SystemState.WAIT_FOR_PASSENGER

        if ctx.last_sign_candidate is not None:
            return SystemState.SIGN_DETECT

        if ctx.segment_just_completed:
            ctx.segment_just_completed = False
            ctx.segment_index = min(
                ctx.segment_index + max(1, ctx.nav_segment_span) - 1,
                len(ctx.route_segments) - 1,
            )
            ctx.nav_segment_span = 1
            segment = ctx.current_segment()
            end_type = segment.end_type if segment is not None else RouteSegment.END_FINISH
            if end_type == RouteSegment.END_PARK_ENTRANCE:
                return SystemState.PARKING
            if end_type == RouteSegment.END_PASSENGER:
                return SystemState.WAIT_FOR_PASSENGER
            # END_FINISH veya (savunmaci - pratikte cikmaz) END_VIA: son segmentse FINISH,
            # degilse ilerlet ve NAVIGATING'de kal - bir sonraki tick'in IDLE dali yeni
            # segmenti gonderir.
            if ctx.is_last_segment():
                return SystemState.FINISH
            ctx.segment_index += 1
            return None

        return None


def _consume_sign(ctx) -> None:
    """Bir tespiti tepkiye donusturdukten sonra temizler - aksi halde ayni tespit sonsuza kadar
    ayni gecisi tekrar tetikler (PARKING/WAIT_FOR_PASSENGER'dan donunce bile)."""
    ctx.last_sign_candidate = None
    ctx.last_sign_candidate_stamp_sec = None
    ctx.last_sign_detection = None
    ctx.last_sign_detection_stamp_sec = None


def _continuous_segments(segments: List[RouteSegment], start_index: int,
                         merge_via_segments: bool = True) -> List[RouteSegment]:
    """Ardışık VIA'ları isteğe bağlı birleştirir; görev/son segmentini ayrı bırakır."""
    remaining = segments[start_index:]
    if not remaining:
        return []
    if not merge_via_segments or remaining[0].end_type != RouteSegment.END_VIA:
        return [remaining[0]]
    selected = []
    for segment in remaining:
        if segment.end_type != RouteSegment.END_VIA:
            break
        selected.append(segment)
    return selected


def _yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _pose_distance(first: PoseStamped, second: PoseStamped) -> float:
    return math.hypot(
        first.pose.position.x - second.pose.position.x,
        first.pose.position.y - second.pose.position.y,
    )


def _mission_finish_reached(segment: Optional[RouteSegment], vehicle_pose: PoseStamped,
                            is_last_segment: bool, front_offset: float,
                            tolerance: float) -> bool:
    """Araç ön uç noktası son görev koordinatının toleransına girdiyse doğru döndürür."""
    if (segment is None or not is_last_segment
            or segment.end_type != RouteSegment.END_FINISH or not segment.poses
            or front_offset < 0.0 or tolerance < 0.0):
        return False

    vehicle_yaw = _yaw_from_quaternion(vehicle_pose.pose.orientation)
    front_x = vehicle_pose.pose.position.x + front_offset * math.cos(vehicle_yaw)
    front_y = vehicle_pose.pose.position.y + front_offset * math.sin(vehicle_yaw)
    target = segment.poses[-1].pose.position
    return math.hypot(target.x - front_x, target.y - front_y) <= tolerance


def _remaining_poses(poses: List[PoseStamped], vehicle_pose: PoseStamped) -> List[PoseStamped]:
    """Rota sırasında aracın geçtiği BAŞ pozları atar; ilk 'önde' pozdan sonrasını korur.

    Yarım-düzlem testi yalnızca baştaki (geçilmiş olabilecek) pozlar için güvenilirdir:
    rotanın ilerisindeki bir dönüş pozunun yönü araca doğru bakabilir (örn. güney dönüşü
    pozu araç henüz güneyindeyken) ve poz-başına saf filtre onu yanlışlıkla 'geçilmiş'
    sayar. O zaman Smac'e verilen dogleg, şeritler arası diyagonal kısayola ve yol kenarı
    direk/bariyer enflasyon bandında sıkışmaya yol açar (35,10 35,20 0,0 regresyonunun
    h1 kama duruşu bununla canlı doğrulandı). Son görev hedefi hiçbir koşulda elenmez;
    Nav2'nin 0.5 m goal checker'ı başarı vermeden FINISH'e geçilmez.
    """
    vx = vehicle_pose.pose.position.x
    vy = vehicle_pose.pose.position.y
    first_ahead = len(poses) - 1
    for index, pose in enumerate(poses[:-1]):
        yaw = _yaw_from_quaternion(pose.pose.orientation)
        rel_x = pose.pose.position.x - vx
        rel_y = pose.pose.position.y - vy
        if math.cos(yaw) * rel_x + math.sin(yaw) * rel_y > 0.0:
            first_ahead = index
            break
    return list(poses[first_ahead:])


def _turn_pairs(poses: List[PoseStamped], min_yaw_change: float):
    """Belirgin yön değişimlerinin giriş ve çıkış teğet pozlarını sırayla döndürür."""
    pairs = []
    for previous, current in zip(poses, poses[1:]):
        previous_yaw = _yaw_from_quaternion(previous.pose.orientation)
        current_yaw = _yaw_from_quaternion(current.pose.orientation)
        yaw_delta = math.atan2(
            math.sin(current_yaw - previous_yaw),
            math.cos(current_yaw - previous_yaw),
        )
        if abs(yaw_delta) >= min_yaw_change:
            pairs.append((previous, current))
    return pairs


def _turn_poses(poses: List[PoseStamped], min_yaw_change: float) -> List[PoseStamped]:
    """Hız sınırı için dönüşlerin çıkış teğetlerini döndürür."""
    exit_ids = {id(exit_pose) for _, exit_pose in _turn_pairs(poses, min_yaw_change)}
    return [pose for pose in poses[1:-1] if id(pose) in exit_ids]


def _setback_pose_index(poses: List[PoseStamped], entry_index: int,
                        setback: float) -> int:
    """Giriş indeksinden rota boyunca en az ``setback`` kadar önceki örneği seçer."""
    approach_index = entry_index
    remaining_setback = max(0.0, setback)
    while approach_index > 0 and remaining_setback > 0.0:
        remaining_setback -= _pose_distance(
            poses[approach_index - 1], poses[approach_index])
        approach_index -= 1
    return approach_index


def _turn_anchor_poses(poses: List[PoseStamped], min_yaw_change: float,
                       entry_setback: float) -> List[PoseStamped]:
    """Dönüş çıkışını ve girişten güvenli mesafe önceki yaklaşım teğetini korur."""
    anchor_ids = set()
    pose_indices = {id(pose): index for index, pose in enumerate(poses)}
    for entry_pose, exit_pose in _turn_pairs(poses, min_yaw_change):
        approach_index = _setback_pose_index(
            poses, pose_indices[id(entry_pose)], entry_setback)
        anchor_ids.add(id(poses[approach_index]))
        anchor_ids.add(id(exit_pose))

    return [pose for pose in poses[:-1] if id(pose) in anchor_ids]


def _route_anchor_poses(poses: List[PoseStamped], min_yaw_change: float,
                        max_spacing: float,
                        turn_entry_setback: float) -> List[PoseStamped]:
    """Dönüş teğetlerini ve seyrek düz-şerit kısıtlarını rota sırasıyla döndürür."""
    anchor_ids = {
        id(pose)
        for pose in _turn_anchor_poses(
            poses, min_yaw_change, turn_entry_setback)
    }
    pose_indices = {id(pose): index for index, pose in enumerate(poses)}
    turn_corridor_ids = set()
    for entry_pose, exit_pose in _turn_pairs(poses, min_yaw_change):
        approach_index = _setback_pose_index(
            poses, pose_indices[id(entry_pose)], turn_entry_setback)
        exit_index = pose_indices[id(exit_pose)]
        turn_corridor_ids.update(
            id(pose) for pose in poses[approach_index + 1:exit_index])

    distance_since_anchor = 0.0
    for previous, current in zip(poses, poses[1:-1]):
        distance_since_anchor += _pose_distance(previous, current)
        if id(current) in anchor_ids or (
                id(current) not in turn_corridor_ids
                and max_spacing > 0.0
                and distance_since_anchor >= max_spacing):
            anchor_ids.add(id(current))
            distance_since_anchor = 0.0
    return [pose for pose in poses[:-1] if id(pose) in anchor_ids]


def _upcoming_turn_distance(turn_pairs, vehicle_pose: PoseStamped,
                            exit_yaw_tolerance: float) -> Optional[float]:
    """Konum ve yönelim bakımından tamamlanmamış en yakın dönüşün çıkış uzaklığını döndürür."""
    vx = vehicle_pose.pose.position.x
    vy = vehicle_pose.pose.position.y
    vehicle_yaw = _yaw_from_quaternion(vehicle_pose.pose.orientation)
    distances = []
    for _entry_pose, exit_pose in turn_pairs:
        exit_yaw = _yaw_from_quaternion(exit_pose.pose.orientation)
        rel_x = exit_pose.pose.position.x - vx
        rel_y = exit_pose.pose.position.y - vy
        exit_is_ahead = math.cos(exit_yaw) * rel_x + math.sin(exit_yaw) * rel_y > 0.0
        yaw_error = abs(math.atan2(
            math.sin(exit_yaw - vehicle_yaw),
            math.cos(exit_yaw - vehicle_yaw),
        ))
        # Çıkış yarım düzlemini geçmek tek başına yeterli değildir: araç hâlâ viraj yönüne
        # hizalanmadıysa hızlanmak dışa taşmayı büyütür. Geçiş ancak iki koşulla tamamlanır.
        if exit_is_ahead or yaw_error > exit_yaw_tolerance:
            distances.append(math.hypot(rel_x, rel_y))
    return min(distances) if distances else None


def _essential_poses(poses: List[PoseStamped], final_min_spacing: float,
                     min_yaw_change: float,
                     max_anchor_spacing: float,
                     turn_entry_setback: float) -> List[PoseStamped]:
    """Tek global yol için seyrek şerit/dönüş kısıtlarını ve kesin son hedefi seçer."""
    if len(poses) < 2:
        return poses
    essential = _route_anchor_poses(
        poses, min_yaw_change, max_anchor_spacing, turn_entry_setback)

    final_pose = poses[-1]
    essential = [
        pose for pose in essential
        if pose is final_pose or _pose_distance(pose, final_pose) >= final_min_spacing
    ]
    if not essential or essential[-1] is not final_pose:
        essential.append(final_pose)
    return essential
