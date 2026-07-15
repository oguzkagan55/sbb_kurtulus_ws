"""sys.path + repo-goreli YAML cozumu - bu test dosyalari colcon build/install OLMADAN,
dogrudan `python3 -m pytest ros2_ws/src/rt_planning/test` ile de calisir (ROTA_PLANLAYICI_PLANI.md
M2)."""
import os
import sys

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_SCRIPTS_DIR = os.path.abspath(os.path.join(_THIS_DIR, "..", "scripts"))
if _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)

# rt_planning/test -> rt_planning -> src -> rt_bringup/maps/route_graph.yaml (M1 ciktisi)
GRAPH_YAML_PATH = os.path.abspath(
    os.path.join(_THIS_DIR, "..", "..", "rt_bringup", "maps", "route_graph.yaml"))

import pytest  # noqa: E402  (sys.path ayarindan sonra import edilmeli)
from route_graph import RouteGraph  # noqa: E402


@pytest.fixture(scope="session")
def graph() -> RouteGraph:
    assert os.path.exists(GRAPH_YAML_PATH), (
        f"{GRAPH_YAML_PATH} bulunamadi - once "
        f"'python3 generate_track.py --graph <bu yol>' calistirilmali (M1)."
    )
    return RouteGraph.load(GRAPH_YAML_PATH)
