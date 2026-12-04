"""現在採用中の分類だけを、待機期限・制御状態と同じ世代で通知する。"""

from types import SimpleNamespace as NS

import pytest

from route_follower.follower_core import AdviceDecision, FollowerCore, Pose, Route, Waypoint


@pytest.fixture
def scene(monkeypatch):
    state = NS(now=100.)
    monkeypatch.setattr('route_follower.follower_core.time.time', lambda: state.now)
    core = state.core = FollowerCore(NS(info=lambda *_: None))
    core.use_ai_advice = True
    core.update_route(Route(1, [Waypoint('target', Pose(10., 0.), left_open=2., right_open=2.)]))
    core.update_pose(Pose(0., 0.))
    core.tick()

    def advance(seconds, *, blocked=True, speed=0.):
        end = state.now + seconds
        while state.now < end - 1e-8:
            state.now = min(end, state.now + .1)
            core.update_wheel_odometry(speed, 0.)
            core.update_hint_stat(blocked, .8, .9, True)
            state.output = core.tick()
        return state.output.state

    state.advance = advance
    advance(2.2)
    state.request = core.take_advice_request()
    return state


def test_pending_decision_has_no_old_class_and_counts_down(scene):
    state = scene.core._make_state_dict()
    assert state['obstacle_phase'] == 'classifying'
    assert state['obstacle_class'] == ''
    assert 9. < state['obstacle_wait_remaining_sec'] <= 10.


@pytest.mark.parametrize('kind,phase', [('person', 'waiting'), ('robot', 'waiting'), ('fixed', 'avoiding')])
def test_accepted_class_and_rationale_follow_actual_action(scene, kind, phase):
    scene.core.submit_advice(AdviceDecision(action='avoid', obstacle_class=kind, confidence=.9,
                                            rationale='直前の画像とLiDARから判断'),
                             context=scene.request.context)
    state = scene.advance(.1)
    assert state['obstacle_phase'] == phase
    assert state['obstacle_class'] == kind
    assert state['obstacle_confidence'] == .9
    assert state['obstacle_rationale'] == '直前の画像とLiDARから判断'
    if kind != 'fixed':
        assert 19. < state['obstacle_wait_remaining_sec'] < 20.


def test_transport_failure_is_shown_as_unknown_not_as_actor(scene):
    scene.core.submit_advice(None, 'cli_failed', scene.request.context)
    state = scene.advance(.1)
    assert state['obstacle_class'] == 'unknown'
    assert state['obstacle_confidence'] == -1.
    assert state['obstacle_rationale'] == 'cli_failed'
    assert state['obstacle_phase'] == 'waiting'


def test_expired_result_cannot_change_current_display(scene):
    scene.advance(10.1)
    before = scene.core._make_state_dict()
    assert not scene.core.submit_advice(AdviceDecision(obstacle_class='person', confidence=.99),
                                        context=scene.request.context)
    assert scene.core._make_state_dict()['obstacle_class'] == before['obstacle_class'] == 'unknown'
    assert before['obstacle_rationale'] == 'timeout'


def test_front_clearance_and_new_route_remove_previous_recognition(scene):
    scene.core.submit_advice(AdviceDecision(action='wait', obstacle_class='person', confidence=.9),
                             context=scene.request.context)
    scene.advance(.1)
    state = scene.advance(.1, blocked=False)
    assert state['obstacle_phase'] == 'none' and state['obstacle_class'] == ''
    scene.core.update_route(Route(2, [Waypoint('new', Pose(15., 0.))], require_manual_start=True))
    state = scene.advance(.1)
    assert state['obstacle_phase'] == 'none' and state['obstacle_class'] == ''


def test_classification_survives_motion_during_its_avoidance(scene):
    scene.core.submit_advice(AdviceDecision(action='avoid', obstacle_class='fixed', confidence=.9),
                             context=scene.request.context)
    scene.advance(.1)
    state = scene.advance(2., speed=.2, blocked=False)
    assert state['obstacle_phase'] == 'avoiding'
    assert state['obstacle_class'] == 'fixed'


def test_queue_actor_hold_reports_recheck_due_without_authorizing_overtaking(scene):
    scene.core.route.waypoints[0].line_stop = True
    scene.core.route.waypoints.append(Waypoint('signal', Pose(20., 0.), signal_stop=True))
    scene.core.submit_advice(AdviceDecision(action='wait', obstacle_class='robot', confidence=.9),
                             context=scene.request.context)
    state = scene.advance(61.)
    assert state['obstacle_phase'] == 'queue_hold'
    assert state['obstacle_class'] == 'robot' and state['obstacle_signal_queue']
    assert state['obstacle_wait_remaining_sec'] == 0.
    assert not scene.core.avoid_active
    assert scene.core.take_advice_request().purpose == 'queue_recheck'


def test_failed_maneuver_display_is_unknown_retry_not_previous_fixed_decision(scene):
    scene.core.submit_advice(AdviceDecision(action='avoid', obstacle_class='fixed', confidence=.9),
                             context=scene.request.context)
    scene.advance(.1)
    scene.core._retry_obstacle('avoidance_failed')
    state = scene.advance(.1)
    assert state['obstacle_class'] == 'unknown'
    assert state['obstacle_rationale'] == 'avoidance_failed'
    assert state['obstacle_phase'] == 'retry_wait'


def test_insufficient_but_recent_hint_is_displayed_as_waiting_for_lidar(scene):
    scene.core._retry_obstacle('no_hint')
    scene.core.update_hint_stat(True, .8, .9, False)
    assert scene.core._make_state_dict()['obstacle_phase'] == 'sensor_wait'
