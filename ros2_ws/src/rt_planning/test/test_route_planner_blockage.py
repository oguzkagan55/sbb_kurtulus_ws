"""_blockage_cb'nin arac-pozu tabanli "baslangic-tarafli hata" tespiti icin regresyon testi.

DURUM_RAPORU 2026-07-13 kor noktasi: eski kod aracin sadece failed_goal'e en yakin kenara
(`edge`) uzakligini kontrol ediyordu. Kama sirasinda failed_goal genelde rotanin ilerisindeki
uzak bir via oldugundan, arac o kenardan uzak ama BASKA (yakin) bir kenarda sikismis olsa bile
kontrol hep "uzak" cikiyor ve masum `edge` yasaklaniyordu."""
from types import SimpleNamespace

from route_graph import Edge, RouteGraph
from route_planner_node import RoutePlannerNode


def _edge(edge_id, x0, y0, x1, y1):
    return Edge(id=edge_id, frm="n0", to="n1", junction=None, from_arm=None,
                movement=None, lane_type="road", polyline=[(x0, y0), (x1, y1)])


def _odom_at(x, y):
    return SimpleNamespace(
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0))))


def _blockage_msg(route_id, x, y, nav_error_code=308):
    return SimpleNamespace(
        route_id=route_id,
        failed_goal=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0))),
        nav_error_code=nav_error_code,
    )


def _fake_node(edges, vehicle_odom, max_distance=4.0):
    node = object.__new__(RoutePlannerNode)
    node._planning_mode = "graph"
    node._graph = RouteGraph(nodes={}, edges=edges, poi=[])
    node._route_id = 42
    node._last_route_edges = edges
    node._latest_odom = vehicle_odom
    node._temporary_blocked_edges = {}
    node._dirty = False
    params = {"blockage_edge_max_distance": max_distance, "blockage_ttl_sec": 30.0}
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node.get_logger = lambda: SimpleNamespace(
        warn=lambda *a, **k: None, info=lambda *a, **k: None, error=lambda *a, **k: None)
    node._mark_dirty = lambda: None
    node._now_sec = lambda: 1000.0
    return node


def test_blockage_does_not_ban_edge_when_vehicle_stuck_near_a_different_edge():
    # failed_goal (uzaktaki via) FAR kenarina yakin eslenir; ama arac NEAR kenarinda sikismis.
    far = _edge("FAR", 100.0, 100.0, 110.0, 100.0)
    near = _edge("NEAR", 0.0, 0.0, 10.0, 0.0)
    node = _fake_node([far, near], vehicle_odom=_odom_at(0.5, 0.1))

    node._blockage_cb(_blockage_msg(route_id=42, x=105.0, y=100.0))

    assert "FAR" not in node._temporary_blocked_edges
    assert "NEAR" not in node._temporary_blocked_edges


def test_blockage_bans_edge_when_vehicle_is_far_from_entire_route():
    # Arac rotanin hicbir kenarina yakin degilse (gercek uzak engel senaryosu), yasaklama
    # normal sekilde devam etmeli - fix bu davranisi bozmamali.
    far = _edge("FAR", 100.0, 100.0, 110.0, 100.0)
    near = _edge("NEAR", 0.0, 0.0, 10.0, 0.0)
    node = _fake_node([far, near], vehicle_odom=_odom_at(500.0, 500.0))

    node._blockage_cb(_blockage_msg(route_id=42, x=105.0, y=100.0))

    assert "FAR" in node._temporary_blocked_edges
