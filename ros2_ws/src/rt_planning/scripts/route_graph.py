#!/usr/bin/env python3
"""ROS'suz rota-graf cekirdegi (ROTA_PLANLAYICI_PLANI.md M2). rclpy YOK, numpy YOK - yalnizca
stdlib + PyYAML. route_planner_node.py (M3) bu modulu import ederek graf uzerinde Dijkstra ile
rota cozer; testler (rt_planning/test/test_route_graph.py) conftest.py sayesinde build'siz
calisir. Graf `generate_track.py --graph` tarafindan uretilir (rt_bringup/maps/route_graph.yaml,
ROTA_PLANLAYICI_PLANI.md M1) - burada YENIDEN uretilmez, yalnizca yuklenir/cozulur.
"""
import heapq
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

import yaml

Point = Tuple[float, float]

VIA = "VIA"
PASSENGER = "PASSENGER"
PARK_ENTRANCE = "PARK_ENTRANCE"
FINISH = "FINISH"


def _dist(a: Point, b: Point) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _polyline_length(pts: List[Point]) -> float:
    return sum(_dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def _yaw_at(pts: List[Point], idx: int) -> float:
    """Sıfır uzunluklu birleşim noktalarını atlayarak yerel polylinenın teğetini döndürür."""
    if len(pts) < 2:
        return 0.0
    idx = max(0, min(idx, len(pts) - 1))
    for next_idx in range(idx + 1, len(pts)):
        dx = pts[next_idx][0] - pts[idx][0]
        dy = pts[next_idx][1] - pts[idx][1]
        if math.hypot(dx, dy) > 1e-9:
            return math.atan2(dy, dx)
    for previous_idx in range(idx - 1, -1, -1):
        dx = pts[idx][0] - pts[previous_idx][0]
        dy = pts[idx][1] - pts[previous_idx][1]
        if math.hypot(dx, dy) > 1e-9:
            return math.atan2(dy, dx)
    return 0.0


def _angle_diff(a: float, b: float) -> float:
    """[0, pi] araliginda en kucuk mutlak aci farki."""
    d = (a - b + math.pi) % (2 * math.pi) - math.pi
    return abs(d)


def min_curve_radius(points: List[Point]) -> float:
    """Ardisik uclu noktalarin cevrel cember yaricapindan minimum egrilik yaricapini kestirir
    (kolineer/duz uclulerde sonsuz doner). Uretimdeki oz-denetimle (generate_track.py) ayni
    yontem - graf degismezi testlerinde YENIDEN dogrulama icin burada da tutulur."""
    min_r = float("inf")
    for i in range(1, len(points) - 1):
        a, b, c = points[i - 1], points[i], points[i + 1]
        ab, bc, ac = _dist(a, b), _dist(b, c), _dist(a, c)
        if ab < 1e-6 or bc < 1e-6 or ac < 1e-6:
            continue
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]))
        if area2 < 1e-9:
            continue
        min_r = min(min_r, (ab * bc * ac) / (2 * area2))
    return min_r


@dataclass
class Edge:
    id: str
    frm: str
    to: str
    junction: Optional[str]
    from_arm: Optional[str]
    movement: Optional[str]
    lane_type: str
    polyline: List[Point]
    length: float = field(init=False)

    def __post_init__(self):
        self.length = _polyline_length(self.polyline)


@dataclass
class Poi:
    node: str
    type: str
    name: str


@dataclass
class Projection:
    """project_pose() sonucu: aracin en yakin kenar uzerindeki izdusumu."""
    edge_id: str
    s: float            # kenar basindan izdusum noktasina kadar yay-uzunlugu
    point: Point
    yaw: float
    lateral: float
    node_to: str


@dataclass
class Target:
    node: str
    end_type: str = VIA
    end_name: str = ""
    edge_id: Optional[str] = None
    s: Optional[float] = None
    projection_point: Optional[Point] = None
    point: Optional[Point] = None
    yaw: Optional[float] = None
    goal_yaw: Optional[float] = None


@dataclass
class RouteLeg:
    end_type: str
    end_name: str
    edge_ids: List[str]
    points: List[Point]
    end_yaw: Optional[float] = None


@dataclass
class RouteResult:
    legs: List[RouteLeg]

    @property
    def edge_ids(self) -> List[str]:
        out: List[str] = []
        for leg in self.legs:
            out.extend(leg.edge_ids)
        return out

    @property
    def length(self) -> float:
        return sum(_polyline_length(leg.points) for leg in self.legs)


@dataclass
class RouteSegmentSamples:
    poses: List[Tuple[float, float, float]]   # (x, y, yaw)
    end_type: str
    end_name: str


class RouteGraph:
    """Yonlu, serit-seviyesi hareket-kenarli graf. Dosyadan yuklenir (YAML uzunluk SAKLAMAZ,
    load() aninda polyline'lardan yeniden hesaplanir - ROTA_PLANLAYICI_PLANI.md M1)."""

    def __init__(self, nodes: Dict[str, Point], edges: List[Edge], poi: List[Poi]):
        self.nodes = nodes
        self.edges: Dict[str, Edge] = {e.id: e for e in edges}
        self.poi = poi
        self.poi_by_node: Dict[str, Poi] = {p.node: p for p in poi}
        self._out_edges: Dict[str, List[Edge]] = {}
        for e in edges:
            self._out_edges.setdefault(e.frm, []).append(e)

    @classmethod
    def load(cls, path: str) -> "RouteGraph":
        with open(path, "r") as f:
            doc = yaml.safe_load(f)
        nodes = {n["id"]: (float(n["x"]), float(n["y"])) for n in doc["nodes"]}
        edges = []
        for e in doc["edges"]:
            polyline = [(float(p[0]), float(p[1])) for p in e["polyline"]]
            edges.append(Edge(id=e["id"], frm=e["from"], to=e["to"], junction=e.get("junction"),
                               from_arm=e.get("from_arm"), movement=e.get("movement"),
                               lane_type=e["lane_type"], polyline=polyline))
        poi = [Poi(node=p["node"], type=p["type"], name=p["name"]) for p in doc.get("poi", [])]
        return cls(nodes, edges, poi)

    def out_edges(self, node_id: str) -> List[Edge]:
        return self._out_edges.get(node_id, [])

    def nearest_edge(self, point: Point, edge_ids=None) -> Tuple[Optional[Edge], float]:
        """Verilen adaylar içinde noktaya en yakın yönlü kenarı ve enine mesafeyi döndürür."""
        candidates = (
            (self.edges[edge_id] for edge_id in edge_ids if edge_id in self.edges)
            if edge_ids is not None else self.edges.values()
        )
        best_edge: Optional[Edge] = None
        best_distance = float("inf")
        for edge in candidates:
            for p0, p1 in zip(edge.polyline, edge.polyline[1:]):
                seg_len = _dist(p0, p1)
                if seg_len < 1e-9:
                    continue
                ux = (p1[0] - p0[0]) / seg_len
                uy = (p1[1] - p0[1]) / seg_len
                along = max(0.0, min(
                    seg_len,
                    (point[0] - p0[0]) * ux + (point[1] - p0[1]) * uy,
                ))
                projection = (p0[0] + along * ux, p0[1] + along * uy)
                distance = _dist(point, projection)
                if distance < best_distance:
                    best_edge = edge
                    best_distance = distance
        return best_edge, best_distance

    # ---- Projeksiyon ----
    def project_pose(self, x: float, y: float, yaw: float, max_lateral: float,
                      max_heading_deg: float = 90.0,
                      heading_weight: float = 2.0,
                      banned: Optional[Set[str]] = None) -> Optional[Projection]:
        """En yakin kenara izdusum. Heading filtresi (max_heading_deg) karsi seride yapismayi
        engeller: teget yonu arac yawindan max_heading_deg'den fazla sapan aday kenarlar,
        salt-mesafe daha kisa olsa da elenir."""
        banned = banned or set()
        best: Optional[Projection] = None
        best_score: Optional[float] = None
        for edge in self.edges.values():
            if edge.id in banned:
                continue
            pts = edge.polyline
            s_acc = 0.0
            for i in range(len(pts) - 1):
                p0, p1 = pts[i], pts[i + 1]
                seg_len = _dist(p0, p1)
                if seg_len < 1e-9:
                    continue
                ux, uy = (p1[0] - p0[0]) / seg_len, (p1[1] - p0[1]) / seg_len
                t = max(0.0, min(seg_len, (x - p0[0]) * ux + (y - p0[1]) * uy))
                proj = (p0[0] + ux * t, p0[1] + uy * t)
                lateral = _dist((x, y), proj)
                if lateral <= max_lateral:
                    seg_yaw = math.atan2(uy, ux)
                    if math.degrees(_angle_diff(yaw, seg_yaw)) <= max_heading_deg:
                        score = lateral + heading_weight * _angle_diff(yaw, seg_yaw)
                        if best_score is None or score < best_score:
                            best_score = score
                            best = Projection(edge_id=edge.id, s=s_acc + t, point=proj,
                                               yaw=seg_yaw, lateral=lateral, node_to=edge.to)
                s_acc += seg_len
        return best

    def snap_target(self, x: float, y: float, poi_snap_radius: float, start=None,
                    banned: Optional[Set[str]] = None, desired_yaw: Optional[float] = None,
                    lateral_weight: float = 2.0, heading_weight: float = 4.0,
                    max_lateral: Optional[float] = None) -> Target:
        """POI yaricap icindeyse tipli hedef; degilse en yakin KENARA izdusup o kenarin VARIS
        dugumu (to) VIA hedefi olarak dondurulur.

        DIKKAT: en yakin DUGUME (node) degil, en yakin KENARA (edge) bakilir - dugumler arasinda
        "_in" tipindeki dugumlere yalnizca TEK bir yonden (o kolun kendisinden) ulasilabilir;
        globalde en yakin dugum bir "_in" dugumu olursa Dijkstra, ona "dogru" yonden yaklasmak
        icin butun grafi dolasmak zorunda kalabilir (canli testte gozlemlendi: bir batili nokta
        icin en yakin dugum sadece DOGUDAN ulasilabilen bir kavsak-giris dugumuydu, cozulen rota
        pisti tam tur dolaniyordu). En yakin KENARIN 'to'su secilince hedef, o kenarin dogal akis
        yonunden (mevcut trafik akisiyla tutarli) her zaman ulasilabilir olur."""
        best_poi: Optional[Poi] = None
        best_poi_d: Optional[float] = None
        for p in self.poi:
            d = _dist(self.nodes[p.node], (x, y))
            if d <= poi_snap_radius and (best_poi_d is None or d < best_poi_d):
                best_poi, best_poi_d = p, d
        if best_poi is not None:
            return Target(node=best_poi.node, end_type=best_poi.type, end_name=best_poi.name)

        # Eski çağrılar için düğüm-snap davranışı korunur. Canlı planlayıcı `start` geçirir ve
        # hedefi rota maliyeti + enine/yön hatasıyla yönlü bir kenarın üzerine eşler.
        best_edge: Optional[Edge] = None
        best_lateral: Optional[float] = None
        best_projection: Optional[Projection] = None
        best_score: Optional[float] = None
        banned = banned or set()
        for edge in self.edges.values():
            if start is not None and edge.id in banned:
                continue
            pts = edge.polyline
            s_acc = 0.0
            for i in range(len(pts) - 1):
                p0, p1 = pts[i], pts[i + 1]
                seg_len = _dist(p0, p1)
                if seg_len < 1e-9:
                    continue
                ux, uy = (p1[0] - p0[0]) / seg_len, (p1[1] - p0[1]) / seg_len
                t = max(0.0, min(seg_len, (x - p0[0]) * ux + (y - p0[1]) * uy))
                proj = (p0[0] + ux * t, p0[1] + uy * t)
                lateral = _dist((x, y), proj)
                if best_lateral is None or lateral < best_lateral:
                    best_lateral = lateral
                    best_edge = edge
                if start is not None and (max_lateral is None or lateral <= max_lateral):
                    candidate = Projection(
                        edge_id=edge.id,
                        s=s_acc + t,
                        point=proj,
                        yaw=math.atan2(uy, ux),
                        lateral=lateral,
                        node_to=edge.to,
                    )
                    route_cost = self._route_cost_to_projection(start, candidate, banned)
                    if route_cost is not None:
                        heading_error = (
                            _angle_diff(desired_yaw, candidate.yaw)
                            if desired_yaw is not None else 0.0
                        )
                        score = (
                            route_cost
                            + lateral_weight * lateral
                            + heading_weight * heading_error
                        )
                        if best_score is None or score < best_score:
                            best_score = score
                            best_projection = candidate
                s_acc += seg_len

        if best_projection is not None:
            edge = self.edges[best_projection.edge_id]
            return Target(
                node=edge.to,
                end_type=VIA,
                end_name="",
                edge_id=edge.id,
                s=best_projection.s,
                projection_point=best_projection.point,
                point=(x, y),
                yaw=best_projection.yaw,
            )
        if best_edge is not None:
            return Target(node=best_edge.to, end_type=VIA, end_name="")

        best_node, best_d = None, None
        for nid, pos in self.nodes.items():
            d = _dist(pos, (x, y))
            if best_d is None or d < best_d:
                best_node, best_d = nid, d
        return Target(node=best_node, end_type=VIA, end_name="")

    def _route_cost_to_projection(self, start, target: Projection,
                                  banned: Set[str]) -> Optional[float]:
        target_edge = self.edges[target.edge_id]
        if isinstance(start, Projection):
            if start.edge_id == target.edge_id and target.s >= start.s:
                return target.s - start.s
            start_edge = self.edges[start.edge_id]
            prefix = start_edge.length - start.s
            start_node = start.node_to
        else:
            prefix = 0.0
            start_node = start
        chain = self._dijkstra(start_node, target_edge.frm, banned)
        if chain is None:
            return None
        return prefix + sum(edge.length for edge in chain) + target.s

    # ---- Dijkstra ----
    def _dijkstra(self, start_node: str, goal_node: str, banned: Set[str]) -> Optional[List[Edge]]:
        if start_node == goal_node:
            return []
        dist: Dict[str, float] = {start_node: 0.0}
        prev: Dict[str, Edge] = {}
        visited: Set[str] = set()
        heap = [(0.0, start_node)]
        while heap:
            d, u = heapq.heappop(heap)
            if u in visited:
                continue
            visited.add(u)
            if u == goal_node:
                break
            for edge in self.out_edges(u):
                if edge.id in banned:
                    continue
                v = edge.to
                nd = d + edge.length
                if v not in dist or nd < dist[v]:
                    dist[v] = nd
                    prev[v] = edge
                    heapq.heappush(heap, (nd, v))
        if goal_node not in dist:
            return None
        chain: List[Edge] = []
        node = goal_node
        while node != start_node:
            edge = prev[node]
            chain.append(edge)
            node = edge.frm
        chain.reverse()
        return chain

    def _subpolyline_from_s(self, edge: Edge, s: float) -> List[Point]:
        pts = edge.polyline
        s_acc = 0.0
        for i in range(len(pts) - 1):
            seg_len = _dist(pts[i], pts[i + 1])
            if s_acc + seg_len >= s - 1e-9:
                t = max(0.0, min(1.0, (s - s_acc) / seg_len)) if seg_len > 1e-9 else 0.0
                start_pt = (pts[i][0] + (pts[i + 1][0] - pts[i][0]) * t,
                            pts[i][1] + (pts[i + 1][1] - pts[i][1]) * t)
                return [start_pt] + pts[i + 1:]
            s_acc += seg_len
        return [pts[-1]]

    def _subpolyline_to_s(self, edge: Edge, s: float) -> List[Point]:
        return list(reversed(self._subpolyline_from_s(
            Edge(id=edge.id, frm=edge.to, to=edge.frm, junction=edge.junction,
                 from_arm=edge.from_arm, movement=edge.movement, lane_type=edge.lane_type,
                 polyline=list(reversed(edge.polyline))),
            edge.length - s,
        )))

    def _subpolyline_between_s(self, edge: Edge, start_s: float, end_s: float) -> List[Point]:
        if end_s < start_s:
            return []
        points = self._subpolyline_from_s(edge, start_s)
        distance = end_s - start_s
        out = [points[0]]
        traversed = 0.0
        for i in range(len(points) - 1):
            seg_len = _dist(points[i], points[i + 1])
            if traversed + seg_len >= distance - 1e-9:
                t = (distance - traversed) / seg_len if seg_len > 1e-9 else 0.0
                out.append((
                    points[i][0] + (points[i + 1][0] - points[i][0]) * t,
                    points[i][1] + (points[i + 1][1] - points[i][1]) * t,
                ))
                return out
            out.append(points[i + 1])
            traversed += seg_len
        return out

    def solve(self, start, targets: List[Target], banned: Optional[Set[str]] = None,
              connector_heading_min_length: float = 2.0) -> Optional[RouteResult]:
        """start: dugum id'si (str) veya project_pose() ciktisi (Projection). targets: sirali
        hedef listesi (birden fazla leg destekler). Herhangi bir leg ulasilamazsa TUM sonuc
        None doner (kismi/doganlanmis rota yok - cagiran yuksek sesle log'lar)."""
        banned = banned or set()
        legs: List[RouteLeg] = []

        if isinstance(start, Projection):
            current_projection: Optional[Projection] = start
            current_node = start.node_to
            prefix_edge = self.edges[start.edge_id]
            prefix_pts = self._subpolyline_from_s(prefix_edge, start.s)
            pending_prefix: Optional[List[Point]] = prefix_pts
            pending_prefix_edge_ids = [] if len(prefix_pts) <= 1 else [prefix_edge.id]
        else:
            current_projection = None
            current_node = start
            pending_prefix = None
            pending_prefix_edge_ids = []

        for target in targets:
            target_edge = self.edges[target.edge_id] if target.edge_id is not None else None
            direct_same_edge = (
                current_projection is not None
                and target_edge is not None
                and current_projection.edge_id == target_edge.id
                and target.s is not None
                and target.s >= current_projection.s
            )
            chain = [] if direct_same_edge else self._dijkstra(
                current_node, target_edge.frm if target_edge is not None else target.node, banned)
            if chain is None:
                return None
            edge_ids = [e.id for e in chain]
            points: List[Point] = []
            if direct_same_edge:
                points = self._subpolyline_between_s(
                    target_edge, current_projection.s, target.s)
                edge_ids = [target_edge.id]
            elif pending_prefix is not None:
                points.extend(pending_prefix)
                edge_ids = pending_prefix_edge_ids + edge_ids
                pending_prefix = None
                pending_prefix_edge_ids = []
            if not points:
                points.append(self.nodes[current_node])
            for e in chain:
                pts = e.polyline
                if points and _dist(points[-1], pts[0]) < 1e-6:
                    points.extend(pts[1:])
                else:
                    points.extend(pts)
            if target_edge is not None and not direct_same_edge:
                partial = self._subpolyline_to_s(target_edge, target.s)
                if points and partial and _dist(points[-1], partial[0]) < 1e-6:
                    points.extend(partial[1:])
                else:
                    points.extend(partial)
                edge_ids.append(target_edge.id)
            if target.point is not None and (
                    not points or _dist(points[-1], target.point) > 1e-6):
                points.append(target.point)
            end_yaw = target.goal_yaw if target.goal_yaw is not None else target.yaw
            if target.goal_yaw is None and target.point is not None and (
                    target.projection_point is not None) and (
                    _dist(target.projection_point, target.point)
                    >= connector_heading_min_length):
                end_yaw = math.atan2(
                    target.point[1] - target.projection_point[1],
                    target.point[0] - target.projection_point[0],
                )
            legs.append(RouteLeg(end_type=target.end_type, end_name=target.end_name,
                                  edge_ids=edge_ids, points=points, end_yaw=end_yaw))
            if target_edge is not None:
                current_projection = Projection(
                    edge_id=target_edge.id,
                    s=target.s,
                    point=target.projection_point,
                    yaw=target.yaw,
                    lateral=0.0,
                    node_to=target_edge.to,
                )
                current_node = target_edge.to
                pending_prefix = self._subpolyline_from_s(target_edge, target.s)
                pending_prefix_edge_ids = (
                    [] if len(pending_prefix) <= 1 else [target_edge.id])
            else:
                current_projection = None
                current_node = target.node
                pending_prefix = None
                pending_prefix_edge_ids = []
        return RouteResult(legs=legs)

    # ---- Yeniden orneklem ----
    def resample(self, route: RouteResult, spacing: float = 4.0,
                 split_via: bool = False) -> List[RouteSegmentSamples]:
        """Sabit yay-uzunlugu araliginda (x,y,yaw) listesi uretir (yaw=teget). Leg sonunda tam
        hedef noktasi HER ZAMAN dahil edilir (orneklem gridine denk gelmese bile). Tipli
        hedeflerde (end_type != VIA) RouteSegment sinirina bolunur; VIA hedefler surekliligi
        bozmaz (sadece bir ara-poz olarak listede yer alir)."""
        segments: List[RouteSegmentSamples] = []
        acc_poses: List[Tuple[float, float, float]] = []

        for leg in route.legs:
            pts = leg.points
            if len(pts) < 2:
                if pts:
                    yaw = acc_poses[-1][2] if acc_poses else 0.0
                    acc_poses.append((pts[0][0], pts[0][1], yaw))
            else:
                cum = [0.0]
                for i in range(len(pts) - 1):
                    cum.append(cum[-1] + _dist(pts[i], pts[i + 1]))
                total = cum[-1]
                if not acc_poses:
                    acc_poses.append((pts[0][0], pts[0][1], _yaw_at(pts, 0)))
                s = spacing
                idx = 0
                while s < total - 1e-6:
                    while cum[idx + 1] < s:
                        idx += 1
                    seg_len = cum[idx + 1] - cum[idx]
                    t = (s - cum[idx]) / seg_len if seg_len > 1e-9 else 0.0
                    p = (pts[idx][0] + (pts[idx + 1][0] - pts[idx][0]) * t,
                         pts[idx][1] + (pts[idx + 1][1] - pts[idx][1]) * t)
                    acc_poses.append((p[0], p[1], _yaw_at(pts, idx)))
                    s += spacing
                end_yaw = leg.end_yaw if leg.end_yaw is not None else _yaw_at(pts, len(pts) - 2)
                acc_poses.append((pts[-1][0], pts[-1][1], end_yaw))

            if leg.end_type != VIA or split_via:
                segments.append(RouteSegmentSamples(poses=acc_poses, end_type=leg.end_type,
                                                      end_name=leg.end_name))
                acc_poses = []

        if acc_poses:
            segments.append(RouteSegmentSamples(poses=acc_poses, end_type=FINISH, end_name=""))
        return segments
