#!/usr/bin/env python3
"""Görev waypoint'lerini, yol kısıtlarını ve geçici Nav2 blokajlarını rota grafında çözer.

ROS'suz Dijkstra/resample çekirdeği route_graph.py'dedir. Bu düğüm güncel araç pozundan kalan
görevi yeniden çözüp /planning/route yayınlar; decision_node rota segmentlerini doğrudan tüketir.
"""
from __future__ import annotations

import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rt_msgs.msg import MissionWaypoints, RoadRestriction, RouteBlockage, RoutePlan, RouteSegment
from std_msgs.msg import UInt32

from rt_planning.route_graph import (
    FINISH, PARK_ENTRANCE, PASSENGER, VIA, Projection, RouteGraph)

_LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)

_END_TYPE_TO_ROS = {
    VIA: RouteSegment.END_VIA,
    PASSENGER: RouteSegment.END_PASSENGER,
    PARK_ENTRANCE: RouteSegment.END_PARK_ENTRANCE,
    FINISH: RouteSegment.END_FINISH,
}

_RESTRICTION_BAN_MOVEMENT = {
    RoadRestriction.BAN_LEFT: "LEFT",
    RoadRestriction.BAN_RIGHT: "RIGHT",
    RoadRestriction.BAN_STRAIGHT: "STRAIGHT",
}
_RESTRICTION_ONLY_MOVEMENT = {
    RoadRestriction.ONLY_LEFT: "LEFT",
    RoadRestriction.ONLY_RIGHT: "RIGHT",
    RoadRestriction.ONLY_STRAIGHT: "STRAIGHT",
}


def _yaw_from_quaternion(q) -> float:
    """geometry_msgs/Quaternion'dan yaw (z-ekseni donusu) cikarir - state_navigating.py'deki ayni
    formulun kopyasi (rt_decision'a capraz-paket bagimliligi kurulmaz, iki dugum bagimsiz kalir)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class RoutePlannerNode(Node):
    def __init__(self):
        super().__init__("route_planner_node")
        self._declare_parameters()

        self._planning_mode = str(self.get_parameter("planning_mode").value).lower()
        if self._planning_mode not in ("graph", "direct"):
            raise ValueError(
                f"planning_mode 'graph' veya 'direct' olmalı, gelen: {self._planning_mode!r}")

        self._graph = None
        if self._planning_mode == "graph":
            graph_path = os.path.join(
                get_package_share_directory(self.get_parameter("graph_package").value),
                self.get_parameter("graph_relative_path").value,
            )
            self._graph = RouteGraph.load(graph_path)
            self.get_logger().info(
                f"{graph_path}: {len(self._graph.nodes)} düğüm, "
                f"{len(self._graph.edges)} kenar yüklendi.")
        else:
            self.get_logger().warn(
                "Haritasız doğrudan planlama etkin: rota grafiği ve yol kısıtı reroute'u "
                "kullanılmayacak; görev waypoint'leri Nav2'ye sırayla verilecek.")

        self._mission_waypoints = []
        self._banned_edges = set()
        self._temporary_blocked_edges = {}
        self._route_progress = 0
        # Süreç yeniden başladığında eski TRANSIENT_LOCAL rota hâlâ DDS önbelleğinde kısa süre
        # kalabilir. Kimliği sıfırdan başlatmak yeni rotayı eski rota ile çakıştırmamalıdır.
        self._route_id = int(time.time_ns() & 0xFFFFFFFF)
        self._latest_odom = None
        self._latest_odom_stamp_sec = None
        # Son cozulen rotanin duz kenar zinciri - RoadRestriction'in junction_id="" durumunda
        # ("rotada onumuzdeki ilk kavsak") aranacak yer burasi.
        self._last_route_edges = None
        self._last_plan_feasible = None
        self._direct_restriction_error = None
        self._dirty = False

        self._route_pub = self.create_publisher(RoutePlan, "/planning/route", _LATCHED_QOS)

        # MissionWaypoints stub'i (manual_mission_waypoints.py) TRANSIENT_LOCAL latched yayinlar -
        # bu dugum ondan once veya sonra baslamis olsun mesaji kacirmaz (decision_node.py ile ayni desen).
        self.create_subscription(MissionWaypoints, "/mission/waypoints", self._waypoints_cb, _LATCHED_QOS)
        odometry_topic = str(self.get_parameter("odometry_topic").value)
        self.create_subscription(Odometry, odometry_topic, self._odom_cb, 10)
        self.create_subscription(RoadRestriction, "/planning/road_restriction", self._restriction_cb, 10)
        self.create_subscription(RouteBlockage, "/planning/route_blockage", self._blockage_cb, 10)
        # decision_node (M5'te) tamamlanan segment sayisini buraya yayinlayacak - simdilik yayinci
        # yok, route_progress 0'da kalir (hicbir hedef atlanmaz) - bu M3'te beklenen bir durum.
        self.create_subscription(UInt32, "/planning/route_progress", self._progress_cb, _LATCHED_QOS)

        retry_hz = self.get_parameter("retry_hz").value
        self.create_timer(1.0 / retry_hz, self._on_timer)

        self.get_logger().info("rt_planning route_planner_node baslatildi.")

    def _declare_parameters(self) -> None:
        self.declare_parameter("planning_mode", "graph")
        self.declare_parameter("odometry_topic", "/odometry/filtered")
        self.declare_parameter("graph_package", "rt_bringup")
        self.declare_parameter("graph_relative_path", "maps/route_graph.yaml")
        self.declare_parameter("resample_spacing", 4.0)
        self.declare_parameter("poi_snap_radius", 6.0)
        self.declare_parameter("projection_max_lateral", 3.0)
        self.declare_parameter("projection_max_heading_deg", 90.0)
        self.declare_parameter("projection_heading_weight", 2.0)
        self.declare_parameter("target_projection_max_lateral", 4.0)
        self.declare_parameter("target_projection_lateral_weight", 2.0)
        self.declare_parameter("target_projection_heading_weight", 4.0)
        self.declare_parameter("connector_heading_min_length", 2.0)
        self.declare_parameter("blockage_edge_max_distance", 4.0)
        self.declare_parameter("blockage_ttl_sec", 30.0)
        self.declare_parameter("retry_hz", 1.0)
        self.declare_parameter("pose_max_age_sec", 2.0)
        self.declare_parameter("direct_frame_id", "map")
        self.declare_parameter("direct_max_leg_distance", 25.0)

    # --- abonelik geri cagirimlari -------------------------------------------------------

    def _waypoints_cb(self, msg: MissionWaypoints) -> None:
        self._mission_waypoints = list(msg.waypoints)
        if self._planning_mode == "direct":
            # Yeni görev, önceki göreve ait topoloji-bağımlı durdurma olayını temizler.
            self._direct_restriction_error = None
        self._mark_dirty()

    def _odom_cb(self, msg: Odometry) -> None:
        self._latest_odom = msg
        self._latest_odom_stamp_sec = self._now_sec()
        # Odom yuksek hizda gelir; burada replan TETIKLENMEZ - yalnizca waypoint/kisit/progress
        # degisince (M3 plani "akis") - tazelik burada yalnizca _pose_is_fresh() icin saklanir.

    def _restriction_cb(self, msg: RoadRestriction) -> None:
        if self._planning_mode == "direct":
            self._direct_restriction_error = (
                "haritasız modda yol kısıtı için güvenli alternatif rota hesaplanamaz")
            self.get_logger().error(
                f"RoadRestriction({msg.restriction}) alındı; "
                f"{self._direct_restriction_error}, araç duracak.")
            self._mark_dirty()
            return
        junction_id = msg.junction_id or self._next_junction_on_route()
        if not junction_id:
            self.get_logger().warn(
                "RoadRestriction: junction_id bos ve rotada onumuzde kavsak yok - yok sayildi.")
            return
        added = self._resolve_restriction_edges(junction_id, msg.restriction)
        if added:
            self._banned_edges |= added
            self.get_logger().info(f"RoadRestriction: {junction_id} -> {sorted(added)} yasaklandi.")
            self._mark_dirty()

    def _blockage_cb(self, msg: RouteBlockage) -> None:
        # DIKKAT: decision_node blokajı yayınladıktan sonra WAITING_REROUTE'ta yeni bir rota
        # bekler. Bu callback'in blokajı işleyemediği HER dalda yine de yeniden çözüm tetiklenir;
        # aksi halde araç sessizce sonsuza dek durur (yasaksız yeniden çözüm zararsızdır - yeni
        # route_id decision'ı IDLE'a döndürür).
        if msg.route_id != self._route_id:
            # Daha yeni rota zaten yayınlandı (latched); decision onu almış/alacak.
            self.get_logger().warn(
                f"Eski rota blokajı yok sayıldı: {msg.route_id} != {self._route_id}.")
            return
        if self._planning_mode == "direct":
            # Alternatif yol topolojisi yoktur. Güncel pozdan aynı kalan waypoint'i yeniden
            # yayınlamak Nav2'nin taze rolling costmap ile bir kez daha çözmesini sağlar;
            # decision_node'un sınırlı retry/kurtarma sayacı sonsuz döngüyü engeller.
            self.get_logger().warn(
                "Nav2 blokajı haritasız modda graf reroute'u olmadan yeniden denenecek.")
            self._mark_dirty()
            return
        if not self._last_route_edges:
            self.get_logger().warn("Nav2 blokajı geldi fakat eşlenecek etkin rota yok.")
            self._mark_dirty()
            return
        point = (msg.failed_goal.pose.position.x, msg.failed_goal.pose.position.y)
        edge, distance = self._graph.nearest_edge(
            point, [candidate.id for candidate in self._last_route_edges])
        max_distance = self.get_parameter("blockage_edge_max_distance").value
        if edge is None or distance > max_distance:
            self.get_logger().warn(
                f"Nav2 blokaj hedefi rotaya eşlenemedi: ({point[0]:.2f}, {point[1]:.2f}), "
                f"mesafe={distance:.2f}m.")
            self._mark_dirty()
            return
        # Araç rotanın herhangi bir kenarının hemen üzerinde/dibindeyse başarısızlık büyük
        # olasılıkla başlangıç-taraflıdır (örn. Smac'in "Start occupied" reddi: footprint köşesi
        # yol kenarının enflasyon bandında). Aracın altındaki kenarı yasaklamak kavşağın öbür
        # yanından dolaşan devasa bir tur üretir ve başlangıç pozu değişmediği için o da
        # planlanamaz. Yasaksız yeniden çözüm yeterlidir. Bilinçli ödün: aracın birkaç metre
        # önüne düşen gerçek bir engel de bu dala girer ve graf-detour yerine Nav2'nin kendi
        # kaçınmasına bırakılır.
        #
        # DIKKAT (DURUM_RAPORU 2026-07-13 kör noktası): arama TÜM _last_route_edges üzerinde
        # yapılmalı, yalnızca `edge` (failed_goal'e en yakın kenar) üzerinde DEĞİL. Kama sırasında
        # failed_goal genelde rotanın ilerisindeki uzak bir via'dır (segmentler tek
        # NavigateThroughPoses isteğinde birleştiği için) - `edge` o uzak via'ya göre seçilir,
        # araç ise tamamen FARKLI (yakın) bir kenarda sıkışmış olabilir. Yalnızca `edge.id`
        # üzerinde arama yapmak aracı hep "o kenara uzak" bulur ve masum `edge`'i yasaklardı.
        vehicle_edge = None
        vehicle_distance = None
        if self._latest_odom is not None:
            vehicle_point = (
                self._latest_odom.pose.pose.position.x,
                self._latest_odom.pose.pose.position.y,
            )
            vehicle_edge, vehicle_distance = self._graph.nearest_edge(
                vehicle_point, [candidate.id for candidate in self._last_route_edges])
        if vehicle_distance is not None and vehicle_distance <= max_distance:
            self.get_logger().warn(
                f"Nav2 hedefi reddedildi fakat araç {vehicle_edge.id} kenarının "
                f"{vehicle_distance:.2f}m yakınında (hedef {edge.id} kenarına {distance:.2f}m "
                f"uzaktan eşlendi) - başlangıç-taraflı hata sayıldı, kenar yasaklanmadan yeniden "
                f"çözülüyor (kod={msg.nav_error_code}).")
            self._mark_dirty()
            return
        ttl = self.get_parameter("blockage_ttl_sec").value
        self._temporary_blocked_edges[edge.id] = self._now_sec() + ttl
        self.get_logger().warn(
            f"Nav2 hedefi reddedildi; {edge.id} kenarı {ttl:.1f}s geçici olarak kapatıldı "
            f"(hedef uzaklığı={distance:.2f}m, kod={msg.nav_error_code}).")
        self._mark_dirty()

    def _progress_cb(self, msg: UInt32) -> None:
        # DIKKAT: burada _mark_dirty() cagirmak feedback dongusune yol acar - decision_node
        # HER yeni rotada (route_id degisince) progress=0 yayinlar; bu callback yeniden cozup
        # yeni bir route_id yayinlarsa decision_node tekrar progress=0 basar - sonsuz dongu
        # (canli testte route_id saniyede yuzlerce arttı, arac hic hareket edemedi). progress
        # yalnizca GELECEKTEKI bir reroute'ta hangi hedeflerin atlanacagini belirlemek icin
        # onbelleklenir - kendi basina yeniden cozume yol ACMAZ.
        self._route_progress = int(msg.data)

    # --- kisit -> kenar-ID cozumu ---------------------------------------------------------

    def _next_junction_on_route(self):
        if not self._last_route_edges:
            return None
        for edge in self._last_route_edges:
            if edge.junction:
                return edge.junction
        return None

    def _resolve_restriction_edges(self, junction_id: str, restriction: int) -> set:
        junction_edges = [e for e in self._graph.edges.values() if e.junction == junction_id]
        if restriction in _RESTRICTION_BAN_MOVEMENT:
            movement = _RESTRICTION_BAN_MOVEMENT[restriction]
            return {e.id for e in junction_edges if e.movement == movement}
        if restriction in _RESTRICTION_ONLY_MOVEMENT:
            movement = _RESTRICTION_ONLY_MOVEMENT[restriction]
            return {e.id for e in junction_edges
                    if e.movement in ("LEFT", "RIGHT", "STRAIGHT") and e.movement != movement}
        self.get_logger().warn(f"RoadRestriction: bilinmeyen restriction kodu {restriction}, yok sayildi.")
        return set()

    # --- planlama --------------------------------------------------------------------------

    def _mark_dirty(self) -> None:
        self._dirty = True
        self._maybe_solve()

    def _on_timer(self) -> None:
        now = self._now_sec()
        expired = [
            edge_id for edge_id, expiry in self._temporary_blocked_edges.items()
            if expiry <= now
        ]
        if expired:
            for edge_id in expired:
                del self._temporary_blocked_edges[edge_id]
            self.get_logger().info(f"Geçici rota blokajları sona erdi: {sorted(expired)}")
            # Başarılı detour sırf TTL doldu diye eski yola geri çekilmez. Yalnız önceki çözüm
            # imkânsızsa blokajın kalkması yeniden deneme sebebidir.
            if self._last_plan_feasible is False:
                self._dirty = True
        if self._dirty:
            self._maybe_solve()

    def _active_banned_edges(self) -> set:
        return self._banned_edges | set(self._temporary_blocked_edges)

    def _maybe_solve(self) -> None:
        if not self._dirty:
            return
        if not self._mission_waypoints:
            self._dirty = False
            return
        if not self._pose_is_fresh():
            return  # dirty kalir - 1 Hz timer taze poz gelene kadar yeniden dener
        self._dirty = False
        self._solve_and_publish()

    def _pose_is_fresh(self) -> bool:
        if self._latest_odom is None:
            return False
        max_age = self.get_parameter("pose_max_age_sec").value
        return (self._now_sec() - self._latest_odom_stamp_sec) <= max_age

    def _solve_and_publish(self) -> None:
        pose = self._latest_odom.pose.pose
        x, y = pose.position.x, pose.position.y
        yaw = _yaw_from_quaternion(pose.orientation)

        if self._planning_mode == "direct":
            self._solve_direct_and_publish(x, y, yaw)
            return

        max_lateral = self.get_parameter("projection_max_lateral").value
        max_heading_deg = self.get_parameter("projection_max_heading_deg").value
        projection_heading_weight = self.get_parameter("projection_heading_weight").value
        poi_snap_radius = self.get_parameter("poi_snap_radius").value
        spacing = self.get_parameter("resample_spacing").value
        connector_heading_min_length = self.get_parameter(
            "connector_heading_min_length").value
        active_banned_edges = self._active_banned_edges()

        proj = self._graph.project_pose(
            x, y, yaw, max_lateral, max_heading_deg, projection_heading_weight,
            banned=active_banned_edges)
        if proj is not None:
            start = proj
        else:
            self.get_logger().warn(
                f"project_pose basarisiz (x={x:.1f}, y={y:.1f}, yaw={math.degrees(yaw):.0f} derece, "
                f"max_lateral={max_lateral}) - en yakin duguma dusuluyor.")
            start = min(self._graph.nodes, key=lambda nid: math.hypot(
                self._graph.nodes[nid][0] - x, self._graph.nodes[nid][1] - y))

        remaining = self._mission_waypoints[self._route_progress:]
        if not remaining:
            self.get_logger().warn("route_progress >= mission_waypoints uzunlugu - cozulecek hedef kalmadi.")
            return

        target_lateral_weight = self.get_parameter("target_projection_lateral_weight").value
        target_heading_weight = self.get_parameter("target_projection_heading_weight").value
        target_max_lateral = self.get_parameter("target_projection_max_lateral").value
        targets = []
        target_start = start
        previous_point = (x, y)
        previous_yaw = yaw
        for index, waypoint in enumerate(remaining):
            incoming_dx = waypoint.x - previous_point[0]
            incoming_dy = waypoint.y - previous_point[1]
            incoming_yaw = (
                math.atan2(incoming_dy, incoming_dx)
                if math.hypot(incoming_dx, incoming_dy) > 1e-6 else previous_yaw
            )
            if index + 1 < len(remaining):
                direction_point = remaining[index + 1]
                dx = direction_point.x - waypoint.x
                dy = direction_point.y - waypoint.y
                outgoing_yaw = (
                    math.atan2(dy, dx)
                    if math.hypot(dx, dy) > 1e-6 else incoming_yaw
                )
                direction_change = abs(math.atan2(
                    math.sin(outgoing_yaw - incoming_yaw),
                    math.cos(outgoing_yaw - incoming_yaw),
                ))
                # Trafik akışı içinde keyfî bir waypoint'te U dönüşü yapılmaz. Sonraki komut
                # 90 dereceden fazla geri dönüyorsa hedef giriş şeridine oturur; Dijkstra bir
                # sonraki yasal kavşaktan dolaşır.
                desired_yaw = outgoing_yaw if direction_change <= math.pi / 2 else incoming_yaw
            else:
                dx = waypoint.x - previous_point[0]
                dy = waypoint.y - previous_point[1]
                desired_yaw = (
                    math.atan2(dy, dx)
                    if math.hypot(dx, dy) > 1e-6 else previous_yaw
                )
            target = self._graph.snap_target(
                waypoint.x,
                waypoint.y,
                poi_snap_radius,
                start=target_start,
                banned=active_banned_edges,
                desired_yaw=desired_yaw,
                lateral_weight=target_lateral_weight,
                heading_weight=target_heading_weight,
                max_lateral=target_max_lateral,
            )
            targets.append(target)
            if target.edge_id is not None:
                edge = self._graph.edges[target.edge_id]
                target_start = Projection(
                    edge_id=edge.id,
                    s=target.s,
                    point=target.projection_point,
                    yaw=target.yaw,
                    lateral=0.0,
                    node_to=edge.to,
                )
            else:
                target_start = target.node
            if index + 1 < len(remaining) and target.end_type == VIA:
                # Ara görev koordinatı yol merkezinde olabilir. Aracı şerit dışına çeken kesin
                # bağlayıcı yerine en yakın yönlü graf izdüşümü geçiş noktası olarak kullanılır.
                target.goal_yaw = target.yaw
                target.point = None
            previous_point = (waypoint.x, waypoint.y)
            previous_yaw = incoming_yaw
        # Son hedef POI'ye denk gelmiyorsa (VIA) FINISH'e cevrilir - resample() aksi halde son
        # bacagi acik birakip hic RouteSegment uretmez (VIA segment sinirini bozmaz).
        if targets[-1].end_type == VIA:
            targets[-1].end_type = FINISH
        result = self._graph.solve(
            start, targets, banned=active_banned_edges,
            connector_heading_min_length=connector_heading_min_length)
        self._route_id = (self._route_id + 1) & 0xFFFFFFFF

        msg = RoutePlan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.route_id = self._route_id
        msg.waypoint_offset = self._route_progress

        if result is None:
            self._last_plan_feasible = False
            msg.feasible = False
            msg.error = "ulasilamaz: graf uzerinde hicbir hedefe yol bulunamadi (bkz. yasakli kenarlar)."
            self._last_route_edges = None
            self._route_pub.publish(msg)
            self.get_logger().error(f"[route {self._route_id}] ULASILAMAZ - arac durur, doganlanmis rota YOK.")
            return

        self._last_plan_feasible = True
        self._last_route_edges = [self._graph.edges[eid] for eid in result.edge_ids]
        # VIA sınırları mesajda korunur; decision_node bunları tek kesintisiz action içinde
        # pass-through pozları olarak birleştirir. Tipli görev noktaları action sınırı kalır.
        segments = self._graph.resample(result, spacing=spacing, split_via=True)
        msg.feasible = True
        msg.error = ""
        msg.segments = [self._to_ros_segment(s, msg.header) for s in segments]
        self._route_pub.publish(msg)

        self.get_logger().info(
            f"[route {self._route_id}] {len(result.edge_ids)} kenar, {result.length:.1f}m: "
            + ">".join(result.edge_ids))

    def _solve_direct_and_publish(self, x: float, y: float, yaw: float) -> None:
        """Kalan ham waypoint'leri graf olmadan, bir Nav2 action'ı/bacak olacak şekilde yayınlar.

        Rolling global costmap yalnız araç çevresindeki sınırlı alanı kapsar. Bu nedenle her
        bacağın mesafesi açıkça sınırlandırılır; uzak hedefe görünmeyen serbest uzay üzerinden
        kör plan üretmek yerine görev ara waypoint istemiyle güvenli biçimde reddedilir.
        """
        remaining = self._mission_waypoints[self._route_progress:]
        if not remaining:
            self.get_logger().warn(
                "route_progress >= mission_waypoints uzunluğu - çözülecek hedef kalmadı.")
            return

        self._route_id = (self._route_id + 1) & 0xFFFFFFFF
        msg = RoutePlan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter("direct_frame_id").value)
        msg.route_id = self._route_id
        msg.waypoint_offset = self._route_progress

        if self._direct_restriction_error is not None:
            msg.feasible = False
            msg.error = self._direct_restriction_error
            self._last_plan_feasible = False
            self._last_route_edges = None
            self._route_pub.publish(msg)
            return

        points = [(float(waypoint.x), float(waypoint.y)) for waypoint in remaining]
        max_leg_distance = float(self.get_parameter("direct_max_leg_distance").value)
        if not math.isfinite(max_leg_distance) or max_leg_distance <= 0.0:
            msg.feasible = False
            msg.error = "direct_max_leg_distance sonlu ve sıfırdan büyük olmalı"
            self._last_plan_feasible = False
            self._last_route_edges = None
            self._route_pub.publish(msg)
            return
        previous_point = (x, y)
        previous_yaw = yaw
        for index, point in enumerate(points):
            leg_distance = math.hypot(
                point[0] - previous_point[0], point[1] - previous_point[1])
            if not all(math.isfinite(value) for value in point) or not math.isfinite(leg_distance):
                msg.feasible = False
                msg.error = "haritasız rota sonlu olmayan waypoint içeriyor"
                break
            if leg_distance > max_leg_distance:
                msg.feasible = False
                msg.error = (
                    f"haritasız rota bacağı {leg_distance:.1f}m; rolling costmap için "
                    f"{max_leg_distance:.1f}m sınırını aşıyor, ara waypoint gerekli")
                break

            if index + 1 < len(points):
                heading_dx = points[index + 1][0] - point[0]
                heading_dy = points[index + 1][1] - point[1]
            else:
                heading_dx = point[0] - previous_point[0]
                heading_dy = point[1] - previous_point[1]
            goal_yaw = (
                math.atan2(heading_dy, heading_dx)
                if math.hypot(heading_dx, heading_dy) > 1e-6 else previous_yaw
            )

            segment = RouteSegment()
            segment.end_type = (
                RouteSegment.END_FINISH
                if index == len(points) - 1 else RouteSegment.END_VIA)
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            pose.pose.orientation.z = math.sin(goal_yaw / 2.0)
            pose.pose.orientation.w = math.cos(goal_yaw / 2.0)
            segment.poses.append(pose)
            msg.segments.append(segment)
            previous_point = point
            previous_yaw = goal_yaw
        else:
            msg.feasible = True
            msg.error = ""

        if not msg.feasible:
            # feasible=false sözleşmesinde kısmi rota tüketilemez; teşhis için yalnız error kalır.
            msg.segments = []

        self._last_plan_feasible = msg.feasible
        self._last_route_edges = None
        self._route_pub.publish(msg)
        if msg.feasible:
            self.get_logger().info(
                f"[route {self._route_id}] haritasız doğrudan rota: "
                f"{len(msg.segments)} sıralı waypoint.")
        else:
            self.get_logger().error(
                f"[route {self._route_id}] HARİTASIZ ROTA REDDEDİLDİ: {msg.error}")

    def _to_ros_segment(self, seg, header) -> RouteSegment:
        out = RouteSegment()
        out.end_type = _END_TYPE_TO_ROS[seg.end_type]
        out.end_name = seg.end_name
        for x, y, yaw in seg.poses:
            p = PoseStamped()
            p.header = header
            p.pose.position.x = x
            p.pose.position.y = y
            p.pose.orientation.z = math.sin(yaw / 2.0)
            p.pose.orientation.w = math.cos(yaw / 2.0)
            out.poses.append(p)
        return out

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = RoutePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
