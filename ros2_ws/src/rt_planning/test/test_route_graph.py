"""route_graph.py (ROS'suz cekirdek) icin repo'nun ilk pytest'i (ROTA_PLANLAYICI_PLANI.md M2).
Build'siz: `python3 -m pytest ros2_ws/src/rt_planning/test -v` (conftest.py sys.path'i ayarlar).
Kavsak/kenar id'leri `ros2_ws/src/rt_bringup/maps/route_graph.yaml` (M1 ciktisi) ile birebir -
graf yeniden uretilirse (generate_track.py --graph) bu id'ler degismedigi surece testler gecerli
kalir (kavsak isimlendirmesi H/V yol indekslerinden turetildigi icin sabit)."""
import math

from route_graph import (
    FINISH,
    PARK_ENTRANCE,
    PASSENGER,
    VIA,
    Projection,
    Target,
    _yaw_at,
    min_curve_radius,
)

MIN_TURN_R = 1.9


def _angle_delta_deg(a, b):
    d = (a - b + math.pi) % (2 * math.pi) - math.pi
    return math.degrees(abs(d))


def _arm_of(node_id):
    return node_id.split(":")[1].split("_")[0]


def test_yaw_skips_duplicate_polyline_join_points():
    points = [(34.75, 17.05), (34.75, 17.05), (26.75, 17.05)]

    assert _angle_delta_deg(_yaw_at(points, 0), math.pi) < 1e-6


def test_nearest_edge_can_be_limited_to_current_route(graph):
    expected = "J_v3_h3:W_N"
    edge, distance = graph.nearest_edge(
        (32.0, -1.75),
        ["ROAD:J_v2_h3_E>J_v3_h3_W", expected],
    )

    assert edge.id == expected
    assert distance < 1e-6


# ---- Graf degismezleri ----

def test_graph_has_expected_shape(graph):
    assert len(graph.nodes) > 50
    assert len(graph.edges) > 50
    assert len(graph.poi) == 4
    poi_types = {p.type for p in graph.poi}
    assert poi_types == {PASSENGER, PARK_ENTRANCE}


def test_no_uturn_edges(graph):
    """Bir kavsakta giris kolu == cikis kolu olan kenar YOK (U-donusu yapisal olarak imkansiz)."""
    for e in graph.edges.values():
        if e.lane_type != "JUNCTION":
            continue
        assert _arm_of(e.frm) != _arm_of(e.to), f"U-donusu kenari bulundu: {e.id}"


def test_edge_curvature_within_min_turn_radius(graph):
    """Butun kenarlarin (yay/Bezier dahil) egrilik yaricapi min donus yaricapini (1.9m) ihlal
    etmez - duz kenarlarda sonsuz doner, atlanir."""
    tol = 0.05
    for e in graph.edges.values():
        r = min_curve_radius(e.polyline)
        assert r >= MIN_TURN_R - tol, f"{e.id}: egrilik yaricapi {r:.2f}m < {MIN_TURN_R}m"


def test_edge_endpoints_match_nodes(graph):
    for e in graph.edges.values():
        assert e.frm in graph.nodes
        assert e.to in graph.nodes
        assert math.hypot(e.polyline[0][0] - graph.nodes[e.frm][0],
                           e.polyline[0][1] - graph.nodes[e.frm][1]) < 0.05
        assert math.hypot(e.polyline[-1][0] - graph.nodes[e.to][0],
                           e.polyline[-1][1] - graph.nodes[e.to][1]) < 0.05


def test_connectivity_representative_matrix(graph):
    """Temsili baslangic/hedef ciftleri arasinda rota bulunabiliyor mu (baglantililik) ve
    orneklenen ardisik pozlar arasi yon farki <=90 derece mi (yumusak sapma, keskin U-benzeri
    sicrama yok)."""
    starts = sorted(n for n in graph.nodes if n.endswith("_in"))
    goals = sorted(n for n in graph.nodes if n.endswith("_out") or n.endswith(":stop")
                    or n == "park_giris")
    pairs = list(zip(starts[::5], goals[::7]))
    assert len(pairs) >= 6

    for start, goal in pairs:
        result = graph.solve(start, [Target(node=goal, end_type=VIA)])
        assert result is not None, f"{start} -> {goal} ulasilamaz olmamali"
        poses = [p for seg in graph.resample(result, spacing=4.0) for p in seg.poses]
        for i in range(len(poses) - 1):
            delta = _angle_delta_deg(poses[i + 1][2], poses[i][2])
            assert delta <= 90.0 + 1e-6, (
                f"{start}->{goal}: ardisik pozlar arasi {delta:.1f} derece (>90)")


# ---- Dijkstra dogrulugu ----

def test_known_route_dijkstra(graph):
    result = graph.solve("J_v0_h3:N_in", [Target(node="J_v2_h3:E_out", end_type=VIA)])
    assert result is not None
    assert result.edge_ids == [
        "J_v0_h3:N_E",
        "ROAD:J_v0_h3_E>J_v1_h3_W",
        "J_v1_h3:W_E",
        "ROAD:J_v1_h3_E>J_v2_h3_W",
        "J_v2_h3:W_E",
    ]


def test_banned_edge_takes_alternate_route(graph):
    banned = {"ROAD:J_v1_h3_E>J_v2_h3_W"}
    result = graph.solve("J_v0_h3:N_in", [Target(node="J_v2_h3:E_out", end_type=VIA)], banned=banned)
    assert result is not None
    assert "DURAK:durak_alt_in" in result.edge_ids
    assert "DURAK:durak_alt_out" in result.edge_ids
    assert "ROAD:J_v1_h3_E>J_v2_h3_W" not in result.edge_ids


def test_all_routes_banned_returns_none(graph):
    """Baslangic dugumunun TEK cikis kenari yasaklanirsa (izole dugum) sonuc None olmali.

    Hicbir doganlanmis/kismi rota uretilmez."""
    only_out = [e.id for e in graph.out_edges("J_v0_h3:N_in")]
    assert only_out == ["J_v0_h3:N_E"]
    result = graph.solve("J_v0_h3:N_in", [Target(node="J_v2_h3:E_out", end_type=VIA)],
                          banned=set(only_out))
    assert result is None


# ---- Orneklem ----

def test_resample_spacing_and_yaw(graph):
    result = graph.solve("J_v0_h2:N_out", [Target(node="J_v0_h1:S_in", end_type=VIA)])
    assert result is not None
    segments = graph.resample(result, spacing=4.0)
    assert len(segments) == 1
    poses = segments[0].poses

    # Kenar tam kuzeye (x=-12.25 sabit, y artan) duz bir ROAD kenari - yaw = pi/2 her ornekte.
    for x, y, yaw in poses:
        assert abs(x - (-12.25)) < 1e-6
        assert abs(_angle_delta_deg(yaw, math.pi / 2)) < 1e-3

    # Ara ornekler tam spacing araliginda, SON ornek ise tam hedef noktasi (grid'e denk gelmese
    # bile) - 14.7m uzunluk icin s=4,8,12 ara + 14.7 tam hedef = 5 poz.
    ys = [p[1] for p in poses]
    assert ys[0] == 20.55
    assert ys[-1] == 35.25
    for i in range(1, len(ys) - 1):
        assert abs((ys[i] - ys[i - 1]) - 4.0) < 1e-6
    assert 0.0 < (ys[-1] - ys[-2]) <= 4.0 + 1e-6


def test_typed_target_splits_segments_via_does_not(graph):
    """Tipli hedefte (PASSENGER) RouteSegment biter; VIA hedefte surer (bolme yok)."""
    targets = [
        Target(node="J_v0_h3:E_out", end_type=VIA),
        Target(node="durak_alt:stop", end_type=PASSENGER, end_name="durak_alt"),
    ]
    result = graph.solve("J_v0_h3:N_in", targets)
    assert result is not None
    segments = graph.resample(result, spacing=4.0)
    # VIA ara-hedef bolme yaratmaz -> tek segment, sonunda tipi PASSENGER.
    assert len(segments) == 1
    assert segments[0].end_type == PASSENGER
    assert segments[0].end_name == "durak_alt"


def test_final_leg_without_explicit_type_becomes_finish(graph):
    result = graph.solve("J_v0_h3:N_in", [Target(node="J_v1_h3:W_out", end_type=VIA)])
    assert result is not None
    segments = graph.resample(result, spacing=4.0)
    assert segments[-1].end_type == FINISH


# ---- Projeksiyon ----

def test_heading_filter_prevents_opposite_lane_snap(graph):
    """Bati yawli poz, heading filtresi sayesinde dogru (bati) seride izdusmeli.

    Dogu-bati koridorunda (J_v0_h3<->J_v1_h3), iki serit y=-1.75 (doguya) ve y=+1.75 (batiya)
    tam ayni yatay mesafede (1.75m) - salt en-yakin-mesafe ile secim YAPILAMAZ (tam berabere).
    Bati yawli (pi) bir poz mesafece esdeger dogu seridine YAPISMAMALI."""
    proj = graph.project_pose(-7.0, 0.0, math.pi, max_lateral=3.0, max_heading_deg=90.0)
    assert proj is not None
    assert isinstance(proj, Projection)
    assert proj.edge_id == "ROAD:J_v1_h3_W>J_v0_h3_E"
    assert proj.point[1] > 0.0, "bati yawli poz yanlislikla dogu (karsi) seride izdusturuldu"


def test_spawn_projection_prefers_straight_edge_over_near_turn(graph):
    """Spawn kavsak icinde donus yayina daha yakin olsa da +x heading duz kenari secmeli."""
    proj = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                              max_heading_deg=90.0, heading_weight=2.0)
    assert proj is not None
    assert proj.edge_id == "J_v1_h3:W_E"
    assert abs(proj.yaw) < 1e-6


def test_projection_excludes_temporarily_blocked_edge(graph):
    blocked = "J_v1_h3:W_E"
    proj = graph.project_pose(
        0.0, 0.0, 0.0, max_lateral=3.0, max_heading_deg=90.0,
        heading_weight=2.0, banned={blocked})

    assert proj is not None
    assert proj.edge_id != blocked


def test_straight_mission_target_keeps_exact_goal_without_loop(graph):
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    target = graph.snap_target(
        20.0, 0.0, poi_snap_radius=6.0, start=start, desired_yaw=0.0,
        lateral_weight=2.0, heading_weight=4.0)
    target.end_type = FINISH
    result = graph.solve(start, [target])

    assert result is not None
    assert result.length < 25.0
    assert result.edge_ids == [
        "J_v1_h3:W_E",
        "ROAD:J_v1_h3_E>J_v2_h3_W",
        "J_v2_h3:W_E",
    ]
    poses = graph.resample(result, spacing=8.0)[0].poses
    assert poses[-1] == (20.0, 0.0, 0.0)


def test_target_projection_does_not_use_banned_edge(graph):
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    banned_edge = "J_v2_h3:W_E"
    target = graph.snap_target(
        20.0, 0.0, poi_snap_radius=6.0, start=start, banned={banned_edge},
        desired_yaw=0.0, lateral_weight=2.0, heading_weight=4.0)

    assert target.edge_id != banned_edge


def test_target_projection_rejects_distant_low_cost_edge(graph):
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    first = graph.snap_target(
        35.0, 10.0, poi_snap_radius=1.0, start=start, desired_yaw=0.0,
        lateral_weight=2.0, heading_weight=4.0, max_lateral=4.0)
    edge = graph.edges[first.edge_id]
    next_start = Projection(
        edge_id=edge.id, s=first.s, point=first.projection_point,
        yaw=first.yaw, lateral=0.0, node_to=edge.to)
    second = graph.snap_target(
        35.0, 20.0, poi_snap_radius=1.0, start=next_start,
        desired_yaw=math.pi / 2.0, lateral_weight=2.0, heading_weight=4.0,
        max_lateral=4.0)

    assert math.dist(second.projection_point, (35.0, 20.0)) <= 4.0
    assert second.s > first.s


def test_resample_can_split_explicit_via_legs(graph):
    route = graph.solve("J_v0_h3:N_in", [
        Target(node="J_v1_h3:W_out", end_type=VIA),
        Target(node="J_v2_h3:W_out", end_type=FINISH),
    ])

    segments = graph.resample(route, spacing=4.0, split_via=True)
    assert [segment.end_type for segment in segments] == [VIA, FINISH]


def test_exact_off_graph_target_uses_connector_heading(graph):
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    target = graph.snap_target(
        35.0, 10.0, poi_snap_radius=1.0, start=start, desired_yaw=0.0,
        lateral_weight=2.0, heading_weight=4.0, max_lateral=4.0)
    target.end_type = FINISH

    result = graph.solve(start, [target])
    final_pose = graph.resample(result, spacing=8.0)[0].poses[-1]
    expected_yaw = math.atan2(
        target.point[1] - target.projection_point[1],
        target.point[0] - target.projection_point[0],
    )

    assert final_pose[:2] == target.point
    assert _angle_delta_deg(final_pose[2], expected_yaw) < 1e-6


def test_intermediate_off_graph_target_can_use_outgoing_heading(graph):
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    target = graph.snap_target(
        35.0, 10.0, poi_snap_radius=1.0, start=start, desired_yaw=0.0,
        lateral_weight=2.0, heading_weight=4.0, max_lateral=4.0)
    target.goal_yaw = math.atan2(
        target.projection_point[1] - target.point[1],
        target.projection_point[0] - target.point[0],
    )

    result = graph.solve(start, [target])
    final_pose = graph.resample(result, spacing=8.0, split_via=True)[0].poses[-1]

    assert _angle_delta_deg(final_pose[2], target.goal_yaw) < 1e-6


def test_projected_intermediate_target_does_not_leave_lane(graph):
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    target = graph.snap_target(
        35.0, 10.0, poi_snap_radius=1.0, start=start,
        desired_yaw=math.pi / 2.0, lateral_weight=2.0,
        heading_weight=4.0, max_lateral=4.0)
    target.goal_yaw = target.yaw
    target.point = None

    result = graph.solve(start, [target])

    assert result.legs[0].points[-1] == target.projection_point
    assert result.legs[0].points[-1] != (35.0, 10.0)


def test_intermediate_target_outgoing_direction_selects_departure_lane(graph):
    """Ara hedefin sonraki bacağı kuzeyse hedef, geliş yönündeki dönüşe değil kuzey şeridine oturur."""
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    incoming_target = graph.snap_target(
        35.0, 10.0, poi_snap_radius=1.0, start=start,
        desired_yaw=math.atan2(10.0, 35.0), lateral_weight=2.0,
        heading_weight=4.0, max_lateral=4.0)
    outgoing_target = graph.snap_target(
        35.0, 10.0, poi_snap_radius=1.0, start=start,
        desired_yaw=math.pi / 2.0, lateral_weight=2.0,
        heading_weight=4.0, max_lateral=4.0)

    assert incoming_target.edge_id == "J_v3_h2:W_N"
    assert outgoing_target.edge_id == "ROAD:J_v3_h3_N>J_v3_h2_S"
    assert _angle_delta_deg(outgoing_target.yaw, math.pi / 2.0) < 1e-6

    incoming_route = graph.solve(start, [incoming_target])
    outgoing_route = graph.solve(start, [outgoing_target])
    assert any(edge_id.startswith("RB:") for edge_id in incoming_route.edge_ids)
    assert not any(edge_id.startswith("RB:") for edge_id in outgoing_route.edge_ids)
    assert "ROAD:J_v2_h3_E>J_v3_h3_W" in outgoing_route.edge_ids


def test_complex_mission_keeps_second_waypoint_on_return_turn(graph):
    """35,10 -> 35,20 -> 0,0 rotasında ikinci hedef kuzeye taşmamalıdır."""
    start = graph.project_pose(0.0, 0.0, 0.0, max_lateral=3.0,
                               max_heading_deg=90.0, heading_weight=2.0)
    first = graph.snap_target(
        35.0, 10.0, poi_snap_radius=1.0, start=start,
        desired_yaw=math.pi / 2.0, lateral_weight=2.0,
        heading_weight=4.0, max_lateral=4.0)
    first_edge = graph.edges[first.edge_id]
    after_first = Projection(
        edge_id=first_edge.id, s=first.s, point=first.projection_point,
        yaw=first.yaw, lateral=0.0, node_to=first_edge.to)
    second = graph.snap_target(
        35.0, 20.0, poi_snap_radius=1.0, start=after_first,
        desired_yaw=math.atan2(-20.0, -35.0), lateral_weight=2.0,
        heading_weight=4.0, max_lateral=4.0)

    assert first.edge_id == "ROAD:J_v3_h3_N>J_v3_h2_S"
    assert _angle_delta_deg(first.yaw, math.pi / 2.0) < 1e-6
    assert second.edge_id == "J_v3_h2:S_W"
    assert _angle_delta_deg(second.yaw, math.pi) < 1e-6

    route = graph.solve(after_first, [second])
    assert route.edge_ids[-1] == "J_v3_h2:S_W"
    assert route.length < 13.0


def test_snap_target_returns_typed_poi_within_radius(graph):
    stop_pos = graph.nodes["durak_alt:stop"]
    target = graph.snap_target(stop_pos[0] + 0.3, stop_pos[1] - 0.2, poi_snap_radius=6.0)
    assert target.node == "durak_alt:stop"
    assert target.end_type == PASSENGER
    assert target.end_name == "durak_alt"


def test_snap_target_falls_back_to_nearest_node_far_from_poi(graph):
    target = graph.snap_target(-12.25, 20.55, poi_snap_radius=6.0)
    assert target.end_type == VIA
    assert target.node in graph.nodes
