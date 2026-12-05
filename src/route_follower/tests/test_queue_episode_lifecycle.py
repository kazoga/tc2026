"""信号待機列は最新の前方開通だけで通常追従を再開する。"""


import pytest

from route_follower.follower_core import (
    AdviceDecision, FollowerCore, FollowerStatus, HintSample, Pose, Route, Waypoint,
)


class QueueScene:
    def __init__(self, monkeypatch, *, distance=10., ai=True):
        self.now = 100.
        monkeypatch.setattr('route_follower.follower_core.time.time', lambda: self.now)
        self.core = FollowerCore()
        self.core.use_ai_advice = ai
        self.pose = Pose(0., 0.)
        self.stop = Waypoint('queue', Pose(distance, 0.), left_open=2., right_open=2., line_stop=True)
        self.signal = Waypoint('signal', Pose(distance + 4., 0.), signal_stop=True)
        self.core.update_route(Route(1, [self.stop, self.signal]))
        self.core.update_pose(self.pose)

    def tick(self, *, blocked=None, seconds=.1, enough=True):
        self.now += seconds
        if blocked is not None:
            self.core.update_hint_stat(blocked, .8, .9, enough)
        return self.core.tick()


@pytest.mark.parametrize('ai', [True, False])
def test_queue_wait_and_follow_can_repeat_without_recovery_or_reroute(monkeypatch, ai):
    scene = QueueScene(monkeypatch, ai=ai)
    core = scene.core
    assert scene.tick(blocked=True).target_pose is None
    core.update_control_inputs(road_blocked=True)
    core._recovery_failures = 5
    core._recovery_required = True
    stopped = scene.tick(blocked=True, seconds=150.)
    assert stopped.target_pose is None
    assert stopped.state['obstacle_phase'] == 'queue_hold'
    assert core.reroute_request_context is None
    assert core.take_advice_request() is None
    assert not core._recovery_required and not core.avoid_subgoals
    assert core.index == 0
    assert scene.tick(blocked=False).target_pose == scene.stop.pose
    assert core.status == FollowerStatus.RUNNING
    assert scene.tick(blocked=True).target_pose is None
    assert core.status == FollowerStatus.WAITING_OBSTACLE


@pytest.mark.parametrize('source', ['local', 'gpt', 'retry', 'reroute'])
def test_entering_queue_discards_in_progress_detour_or_wait(monkeypatch, source):
    scene = QueueScene(monkeypatch, distance=25.)
    core = scene.core
    scene.tick(blocked=True)
    if source in ('local', 'gpt'):
        assert core._start_avoidance_sequence(scene.stop, scene.pose, .8, .9)
        core.status = FollowerStatus.AVOIDING
        core._recovery_active = source == 'gpt'
    elif source == 'retry':
        core._retry_obstacle('no_hint')
    else:
        core._enter_waiting_reroute()
    core.update_pose(Pose(10., 0.))
    stopped = scene.tick(blocked=True)
    assert stopped.target_pose is None
    assert not core._recovery_active and not core.avoid_subgoals
    assert not core._obstacle_retry_pending and core.reroute_request_context is None
    assert scene.tick(blocked=False).target_pose == scene.stop.pose


def test_queue_resumes_on_fresh_clearance_and_uses_latest_blocked_sample(monkeypatch):
    scene = QueueScene(monkeypatch)
    core = scene.core
    assert scene.tick().target_pose is None
    assert scene.tick(blocked=False, enough=False).target_pose is None
    for _ in range(core.hint_min_samples):
        core.update_hint(HintSample(scene.now, False, 0., 0.))
    assert scene.tick().target_pose == scene.stop.pose
    core.update_hint(HintSample(scene.now, True, .8, .9))
    assert core._get_hint_snapshot()[0] is False
    assert scene.tick().target_pose is None
    assert scene.tick(seconds=core.advice_hint_timeout_sec + 1.).target_pose is None
    assert scene.tick(blocked=False).target_pose == scene.stop.pose
    assert scene.tick(seconds=core.advice_hint_timeout_sec + 1.).target_pose is None


@pytest.mark.parametrize('distance,inside', [(15., True), (15.01, False), (160., False)])
def test_queue_entry_uses_approach_distance(monkeypatch, distance, inside):
    scene = QueueScene(monkeypatch, distance=distance)
    output = scene.tick(blocked=True)
    assert (output.target_pose is None) is inside


def test_queue_hold_continues_after_small_localization_change(monkeypatch):
    scene = QueueScene(monkeypatch, distance=15.)
    assert scene.tick(blocked=True).target_pose is None
    scene.core.update_pose(Pose(-.1, 0.))
    assert scene.tick(blocked=True, seconds=120.).target_pose is None
    assert scene.core.take_advice_request() is None
    assert scene.tick(blocked=False).target_pose == scene.stop.pose


def test_reject_avoidance_that_can_reach_queue_from_outside(monkeypatch):
    scene = QueueScene(monkeypatch, distance=16.)
    core = scene.core
    assert scene.tick(blocked=True).target_pose == scene.stop.pose
    assert not core._start_avoidance_sequence(scene.stop, scene.pose, .8, .9)
    assert not core.avoid_subgoals
    core.update_pose(Pose(-10., 0.))
    scene.tick(blocked=True)
    assert core._start_avoidance_sequence(scene.stop, core.current_pose, .8, .9)


def test_old_classification_arriving_after_queue_entry_is_ignored(monkeypatch):
    scene = QueueScene(monkeypatch, distance=16.)
    core = scene.core
    scene.tick(blocked=True)
    core._advice_stop_since = scene.now
    request = core.take_advice_request()
    assert request is not None
    core.update_pose(Pose(1., 0.))
    assert scene.tick(blocked=True).target_pose is None
    assert not core.submit_advice(AdviceDecision(action='avoid'), context=request.context)
    assert core.take_advice_request() is None
