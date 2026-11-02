"""ROS を起動せず、非同期 action の世代・期限・取消しを確認する。"""

import threading
from types import MethodType, SimpleNamespace as NS

import pytest

from route_follower.route_follower_node import RouteFollowerNode


def harness(context=(1, 2, 3)):
    calls, warnings, cancelled = [], [], []
    handle = NS(cancel_goal_async=lambda: cancelled.append(True))
    node = NS(
        _advice_lock=threading.Lock(), _advice_context=context,
        _advice_result_ready=False, _advice_result=None, _advice_reason='',
        _advice_deadline=110.0, _advice_goal_handle=handle,
        core=NS(advice_request_context=context,
                submit_advice=lambda *args: calls.append(args)),
        get_logger=lambda: NS(warn=warnings.append),
    )
    for name in ('_store_advice_result', '_on_advice_result'):
        setattr(node, name, MethodType(getattr(RouteFollowerNode, name), node))
    return node, calls, warnings, cancelled


def test_old_result_cannot_replace_new_request_or_deadline(monkeypatch):
    monkeypatch.setattr('route_follower.route_follower_node.time.monotonic', lambda: 100.0)
    node, calls, _, cancelled = harness()
    RouteFollowerNode._store_advice_result(node, NS(action='wait'), '', (1, 2, 2))
    RouteFollowerNode._process_advice_result(node)
    assert not node._advice_result_ready
    assert node._advice_context == (1, 2, 3)
    assert node._advice_deadline == 110.0
    assert not calls and not cancelled


def test_late_goal_acceptance_is_cancelled_without_replacing_current_handle():
    node, calls, _, _ = harness()
    current = node._advice_goal_handle
    cancelled = []
    old_handle = NS(accepted=True, cancel_goal_async=lambda: cancelled.append(True))
    RouteFollowerNode._on_advice_goal_response(node, NS(result=lambda: old_handle), (1, 2, 2))
    assert cancelled == [True]
    assert node._advice_goal_handle is current
    assert not calls


@pytest.mark.parametrize('ready', [False, True])
def test_timeout_cancels_goal_and_rejects_even_late_ready_result(monkeypatch, ready):
    monkeypatch.setattr('route_follower.route_follower_node.time.monotonic', lambda: 110.0)
    node, calls, _, cancelled = harness()
    node._advice_result_ready = ready
    node._advice_result = NS(action='wait')
    RouteFollowerNode._process_advice_result(node)
    assert cancelled == [True]
    assert calls == [(None, 'timeout', (1, 2, 3))]
    assert node._advice_context is None
    node._store_advice_result(NS(action='wait'), '', (1, 2, 3))
    assert not node._advice_result_ready


def test_route_change_cancels_inflight_request_and_drops_ready_result(monkeypatch):
    monkeypatch.setattr('route_follower.route_follower_node.time.monotonic', lambda: 100.0)
    node, calls, _, cancelled = harness()
    node.core.advice_request_context = None
    node._advice_result_ready = True
    node._advice_result = NS(action='wait')
    RouteFollowerNode._process_advice_result(node)
    assert cancelled == [True]
    assert not calls
    assert node._advice_context is None


def test_current_result_is_delivered_once_with_its_request_identity(monkeypatch):
    monkeypatch.setattr('route_follower.route_follower_node.time.monotonic', lambda: 100.0)
    node, calls, _, cancelled = harness()
    decision = NS(action='wait')
    node._store_advice_result(decision, '', (1, 2, 3))
    RouteFollowerNode._process_advice_result(node)
    RouteFollowerNode._process_advice_result(node)
    assert calls == [(decision, '', (1, 2, 3))]
    assert not cancelled
