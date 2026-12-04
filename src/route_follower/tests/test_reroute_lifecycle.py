"""再計画の遅着・無応答が新しい経路や次の試行を妨げないことを検査する。"""

from concurrent.futures import Future
from threading import Lock
from types import MethodType, SimpleNamespace as NS

import pytest

from tc_route_msgs.srv import ReportStuck
from route_follower.route_follower_node import FollowerStatus, RouteFollowerNode


def harness():
    requests, futures, failures = [], [], []

    def call(req):
        requests.append(req)
        future = Future()
        futures.append(future)
        return future

    core = NS(status=FollowerStatus.WAITING_REROUTE, reroute_request_context=(1, 0, 1),
              route_version=1, index=0, avoid_attempt_count=9,
              last_stagnation_reason='road_blocked', last_applied_offset_m=.5,
              get_current_waypoint_label=lambda: 'target', get_current_pose=lambda: None,
              get_hint_front_blocked=lambda: True, notify_reroute_failed=failures.append)
    node = NS(core=core, _report_lock=Lock(), _report_stuck_pending=False,
              _report_stuck_result=None, _report_stuck_result_ready=False,
              _report_stuck_context=None, _report_stuck_future=None,
              cli_report_stuck=NS(service_is_ready=lambda: True, call_async=call),
              report_stuck_service_name='/report_stuck', _latest_pose_stamped=None,
              get_logger=lambda: NS(info=lambda *_: None, warn=lambda *_: None,
                                    error=lambda *_: None))
    for name in ('_handle_stuck_report', '_process_report_stuck_result',
                 '_normalize_reason_label', '_convert_reason_code'):
        setattr(node, name, MethodType(getattr(RouteFollowerNode, name), node))
    return node, requests, futures, failures


def test_late_failure_cannot_stop_new_route():
    node, _, futures, failures = harness()
    node._handle_stuck_report()
    node.core.route_version = 2
    node.core.status = FollowerStatus.RUNNING
    node.core.reroute_request_context = None
    futures[0].set_result(ReportStuck.Response(decision_code=ReportStuck.Response.DECISION_FAILED))
    node._process_report_stuck_result()
    assert failures == []
    assert not node._report_stuck_pending and node._report_stuck_context is None


def test_no_response_does_not_keep_next_retry_pending():
    node, requests, futures, failures = harness()
    node._handle_stuck_report()
    node.core.status = FollowerStatus.WAITING_OBSTACLE
    node.core.reroute_request_context = None
    node._process_report_stuck_result()
    assert futures[0].cancelled()
    node.core.status = FollowerStatus.WAITING_REROUTE
    node.core.reroute_request_context = (1, 0, 2)
    node._handle_stuck_report()
    assert len(requests) == 2 and node._report_stuck_pending
    assert node._report_stuck_context == (1, 0, 2)
    assert failures == []


@pytest.mark.parametrize('response', [None, ReportStuck.Response(
    decision_code=ReportStuck.Response.DECISION_REPLAN)])
def test_only_one_request_per_wait_window_even_without_replacement_route(response):
    node, requests, futures, _ = harness()
    node._handle_stuck_report()
    futures[0].set_result(response)
    node._process_report_stuck_result()
    for _ in range(10):
        node._handle_stuck_report()
    assert len(requests) == 1


def test_current_failed_response_is_applied_once():
    node, _, futures, failures = harness()
    node._handle_stuck_report()
    futures[0].set_result(ReportStuck.Response(
        decision_code=ReportStuck.Response.DECISION_FAILED, note='no route'))
    node._process_report_stuck_result()
    node._process_report_stuck_result()
    assert failures == ['no route']


def test_service_call_exception_is_retryable():
    node, _, _, failures = harness()

    def disconnected(_):
        raise RuntimeError('disconnected')

    node.cli_report_stuck.call_async = disconnected
    node._handle_stuck_report()
    assert failures == ['report_stuck_call_failed']


def test_large_internal_attempt_count_cannot_overflow_service_message():
    node, requests, _, _ = harness()
    node.core.avoid_attempt_count = 1 << 50
    node._handle_stuck_report()
    assert requests[0].avoid_trial_count == (1 << 32) - 1
