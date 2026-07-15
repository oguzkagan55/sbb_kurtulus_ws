"""_update_nav_progress_watchdog icin regresyon testi.

2026-07-14 canli gozlem: Nav2'nin kendi progress_checker'i (movement_time_allowance=10.0)
duz bir yol parcasinda arac donuk kalirken 200+ saniye boyunca hic PATIENCE_EXCEEDED
bildirmedi - BT'nin periyodik replan dongusu ilerleme tabanini arac hareket etmeden de
sifirlayabiliyor. Bu testler, Nav2'den bagimsiz kendi poz/zaman takibimizin dogru
tetiklendigini (ve gereksiz yere tetiklenmedigini) dogrular."""
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

from decision_node import DecisionNode, _pose_distance  # noqa: E402


def _pose(x, y):
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0)))


def _fake_node(nav_goal_status, current_pose, now, params=None):
    node = object.__new__(DecisionNode)
    node.ctx = SimpleNamespace(nav_goal_status=nav_goal_status, current_pose=current_pose)
    node._progress_watchdog_baseline_pose = None
    node._progress_watchdog_baseline_time = None
    node._active_goal_handle = None
    node._goal_send_seq = 5
    node._now_sec = lambda: now['value']
    node.get_logger = lambda: SimpleNamespace(warn=lambda *_a, **_k: None, error=lambda *_a, **_k: None)
    default_params = {
        'nav_progress_watchdog_min_movement_m': 0.5,
        'nav_progress_watchdog_timeout_sec': 15.0,
    }
    default_params.update(params or {})
    node.get_parameter = lambda name: SimpleNamespace(value=default_params[name])
    node._on_goal_finished_failure_calls = []
    node._on_goal_finished_failure = lambda **kwargs: node._on_goal_finished_failure_calls.append(kwargs)
    return node


def test_pose_distance():
    assert _pose_distance(_pose(0.0, 0.0), _pose(3.0, 4.0)) == 5.0


def test_inactive_when_no_goal():
    now = {'value': 0.0}
    node = _fake_node('IDLE', _pose(1.0, 1.0), now)
    node._update_nav_progress_watchdog()
    now['value'] = 100.0
    node._update_nav_progress_watchdog()
    assert node._on_goal_finished_failure_calls == []
    assert node._progress_watchdog_baseline_pose is None


def test_no_trigger_before_timeout_without_movement():
    now = {'value': 0.0}
    node = _fake_node('ACTIVE', _pose(10.0, 10.0), now)
    node._update_nav_progress_watchdog()  # taban pozu/zamani bu cagrida kurulur
    now['value'] = 10.0  # < 15.0s esik
    node._update_nav_progress_watchdog()
    assert node._on_goal_finished_failure_calls == []


def test_movement_resets_baseline_and_prevents_trigger():
    now = {'value': 0.0}
    node = _fake_node('ACTIVE', _pose(10.0, 10.0), now)
    node._update_nav_progress_watchdog()  # taban = (10,10) @ t=0
    now['value'] = 14.0
    node.ctx.current_pose = _pose(10.6, 10.0)  # 0.6m >= min_movement(0.5) -> taban tazelenir
    node._update_nav_progress_watchdog()
    now['value'] = 20.0  # yeni tabandan (t=14) sadece 6s gecti, esik asilmadi
    node._update_nav_progress_watchdog()
    assert node._on_goal_finished_failure_calls == []


def test_triggers_after_timeout_without_movement():
    now = {'value': 0.0}
    node = _fake_node('ACTIVE', _pose(38.15, 12.7), now)
    node._update_nav_progress_watchdog()  # taban kurulur @ t=0
    now['value'] = 15.1  # > 15.0s esik, arac hic hareket etmedi
    node._update_nav_progress_watchdog()
    assert len(node._on_goal_finished_failure_calls) == 1
    assert node._on_goal_finished_failure_calls[0]['error_code'] == 800
    # tetiklendikten sonra bekleyen gec-CANCELED sonucunu gecersiz kilmak icin seq artmis olmali
    assert node._goal_send_seq == 6
    assert node._progress_watchdog_baseline_pose is None


def test_cancels_active_goal_handle_on_trigger():
    now = {'value': 0.0}
    node = _fake_node('ACTIVE', _pose(0.0, 0.0), now)
    node._update_nav_progress_watchdog()
    cancel_calls = []
    node._active_goal_handle = SimpleNamespace(cancel_goal_async=lambda: cancel_calls.append(True))
    now['value'] = 20.0
    node._update_nav_progress_watchdog()
    assert cancel_calls == [True]


def test_front_goal_completion_cancels_without_failure_or_reroute():
    node = object.__new__(DecisionNode)
    cancel_calls = []
    node.ctx = SimpleNamespace(
        nav_goal_status='ACTIVE',
        nav_goal_retry_count=2,
        nav_reroute_attempt_count=1,
        nav_use_reeds_shepp_recovery=True,
        nav_unstick_attempt_count=1,
    )
    node._active_goal_handle = SimpleNamespace(
        cancel_goal_async=lambda: cancel_calls.append(True))
    node._active_goal_pose_key = ('goal',)
    node._active_goal_pose = _pose(20.0, 0.0)
    node._active_planner_id = 'DUBIN'
    node._goal_send_seq = 7
    node._progress_watchdog_baseline_pose = _pose(19.0, 0.0)
    node._progress_watchdog_baseline_time = 42.0
    node.get_logger = lambda: SimpleNamespace(info=lambda *_a, **_k: None)

    assert node._complete_active_nav_goal()
    assert cancel_calls == [True]
    assert node._goal_send_seq == 8
    assert node.ctx.nav_goal_status == 'SUCCEEDED'
    assert node.ctx.nav_goal_retry_count == 0
    assert node.ctx.nav_reroute_attempt_count == 0
    assert not node.ctx.nav_use_reeds_shepp_recovery
    assert node.ctx.nav_unstick_attempt_count == 0
    assert node._active_goal_handle is None
    assert node._progress_watchdog_baseline_pose is None
