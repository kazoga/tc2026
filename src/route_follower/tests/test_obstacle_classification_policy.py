"""停止確認からの20/60秒期限、列の追越禁止、古い応答の失効を検査する。"""

import pytest

from route_follower.follower_core import AdviceDecision, FollowerCore, FollowerStatus, Pose, Route, Waypoint


class Scenario:
    def __init__(self, monkeypatch, width=2.0):
        self.now = 100.0
        monkeypatch.setattr('route_follower.follower_core.time.time', lambda: self.now)
        self.core = FollowerCore()
        self.core.use_ai_advice = True
        self.core.update_route(Route(1, [Waypoint('target', Pose(10, 0), left_open=width, right_open=width)]))
        self.core.update_pose(Pose(0, 0))
        self.core.tick()
        for _ in range(11):
            self.advance(.2)
        self.confirmed = self.now
        self.request = self.core.take_advice_request()
        assert self.request is not None

    def advance(self, seconds, *, blocked=True, hints=True, moving=False):
        target = self.now + seconds
        while self.now < target - 1e-8:
            self.now = min(target, self.now + .1)
            self.core.update_wheel_odometry(.2 if moving else 0., 0.)
            if hints:
                self.core.update_hint_stat(blocked, .8, .9, True)
            self.output = self.core.tick()


@pytest.mark.parametrize('kind', ['cone', 'pole', 'grass', 'fixed'])
def test_fixed_obstacle_is_avoided_as_soon_as_classification_arrives(monkeypatch, kind):
    s = Scenario(monkeypatch)
    s.advance(4.)
    s.core.submit_advice(AdviceDecision(action='avoid', obstacle_class=kind, confidence=.9), context=s.request.context)
    s.advance(.1)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.now - s.confirmed < 5.
    assert s.core.last_stagnation_reason == 'fixed_obstacle'


@pytest.mark.parametrize('response,limit', [
    ('person',20.),('robot',20.),('unknown',20.),('low_confidence',20.),
    ('parse_error',20.),('stale_camera',20.),
    ('network_failure',20.),('server_unavailable',20.),('no_response',20.)])
def test_actor_unknown_and_network_failure_wait_twenty_seconds(monkeypatch, response, limit):
    s = Scenario(monkeypatch)
    s.advance(5.)
    if response == 'network_failure':
        s.core.submit_advice(None, 'cli_failed', s.request.context)
    elif response in ('low_confidence','parse_error','stale_camera','server_unavailable'):
        s.core.submit_advice(None, response, s.request.context)
    elif response != 'no_response':
        # 短い待機や回避の提案でも、人・ロボット・不明を即回避しない。
        s.core.submit_advice(AdviceDecision(action='avoid', wait_sec=.1,
                                          obstacle_class=response, confidence=.99), context=s.request.context)
    s.advance(limit-5.-.3)
    assert s.core.status in (FollowerStatus.WAITING_OBSTACLE, FollowerStatus.STAGNATION_DETECTED)
    assert not s.core.avoid_active
    s.advance(.4)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core.last_stagnation_reason == 'wait_timeout'
    assert not s.core.submit_advice(AdviceDecision(action='wait'), context=s.request.context)


def test_fresh_front_clearance_resumes_without_waiting_for_gpt(monkeypatch):
    s = Scenario(monkeypatch)
    s.advance(1., blocked=False)
    assert s.core.status == FollowerStatus.RUNNING
    assert s.core.advice_request_context is None


def test_expired_lidar_does_not_resume_or_authorize_avoidance(monkeypatch):
    s = Scenario(monkeypatch)
    s.core.submit_advice(None, 'timeout', s.request.context)
    s.advance(31., hints=False)
    assert s.core.status in (FollowerStatus.WAITING_OBSTACLE, FollowerStatus.STAGNATION_DETECTED)
    assert not s.core.avoid_active
    s.advance(.1)
    assert s.core.status == FollowerStatus.AVOIDING


def test_no_space_at_deadline_keeps_the_existing_target(monkeypatch):
    s = Scenario(monkeypatch, width=0.)
    s.advance(30.1)
    assert not s.core.avoid_active
    assert s.core.last_stagnation_reason == 'no_space'
    assert s.core.last_target == Pose(10, 0)


def test_stopped_at_registered_stop_does_not_request_classification(monkeypatch):
    s = Scenario(monkeypatch)
    s.core.update_route(Route(2, [Waypoint('stop', Pose(0, 0), line_stop=True)]))
    s.advance(.1)
    assert s.core.status in (FollowerStatus.ALIGNING_STOP, FollowerStatus.WAITING_STOP)
    assert s.core.take_advice_request() is None


def test_answer_deadline_is_ten_seconds_and_does_not_extend_the_twenty_second_wait(monkeypatch):
    s = Scenario(monkeypatch)
    s.advance(10.1)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core.advice_request_context is None
    assert s.core.obstacle_wait_until == pytest.approx(s.confirmed + 20.)
    late = AdviceDecision(obstacle_class='cone', confidence=.99)
    assert not s.core.submit_advice(late, context=s.request.context)
    s.advance(10.)
    assert s.core.status == FollowerStatus.AVOIDING


def test_fixed_class_cannot_override_wait_for_a_nearby_actor(monkeypatch):
    s=Scenario(monkeypatch)
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class='cone',confidence=.99),context=s.request.context)
    s.advance(.1)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert not s.core.avoid_active


@pytest.mark.parametrize('kind', ['person','robot'])
def test_only_recognized_actors_in_signal_queue_wait_sixty_then_hold_without_overtaking(monkeypatch, kind):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.advance(5.)
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class=kind,confidence=.9,
                                     signal_wait_queue=True),context=s.request.context)
    s.advance(54.7)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core.obstacle_wait_until == pytest.approx(s.confirmed+60.)
    s.advance(.4)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core.last_stagnation_reason == 'signal_queue_blocked'
    assert not s.core.avoid_active
    s.advance(10.,blocked=False)
    assert s.core.status == FollowerStatus.RUNNING


@pytest.mark.parametrize('kind,signal,distance,queue,confidence', [
    ('person',False,10.,True,.9),
    ('unknown',True,10.,True,.9),('cone',True,10.,True,.9),
    ('robot',True,10.,True,.4)])
def test_queue_wait_applies_to_every_class_in_queue_stop_section(
        monkeypatch,kind,signal,distance,queue,confidence):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].line_stop=signal
    if signal:
        s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.core.route.waypoints[0].pose=Pose(distance,0.)
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class=kind,confidence=confidence,
                                     signal_wait_queue=queue),context=s.request.context)
    s.advance(.1)
    assert s.core.obstacle_wait_until == pytest.approx(s.confirmed+(60. if signal else 20.))


def test_queue_context_uses_the_stop_before_signal_and_excludes_other_sections(monkeypatch):
    s=Scenario(monkeypatch)
    s.core.route.waypoints=[Waypoint('previous',Pose(2.,0.),line_stop=True),
                           Waypoint('queue',Pose(5.,0.),line_stop=True),
                           Waypoint('signal',Pose(10.,0.),signal_stop=True)]
    assert s.core._signal_queue_stop_ahead_distance() == float('inf')
    s.core.index=1
    assert s.core._signal_queue_stop_ahead_distance() == pytest.approx(5.)
    s.core.index=2
    assert s.core._signal_queue_stop_ahead_distance() == float('inf')


@pytest.mark.parametrize('response', ['cone','pole','grass','fixed','unknown',
                                      'low_confidence','network_failure','no_response'])
def test_queue_fixed_unknown_and_unavailable_wait_sixty_then_avoid(monkeypatch,response):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.advance(5.)
    if response in ('network_failure','low_confidence'):
        s.core.submit_advice(None,'cli_failed' if response=='network_failure' else response,s.request.context)
    elif response!='no_response':
        s.core.submit_advice(AdviceDecision(action='avoid' if response!='unknown' else 'wait',
                                         obstacle_class=response,confidence=.9),context=s.request.context)
    s.advance(54.7)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert not s.core.avoid_active
    assert s.core.obstacle_wait_until==pytest.approx(s.confirmed+60.)
    s.advance(.4)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core.last_stagnation_reason == 'wait_timeout'


@pytest.mark.parametrize('blocked', [True,False])
def test_queue_recovery_requires_fresh_lidar_and_front_clearance_resumes_early(monkeypatch,blocked):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class='unknown',confidence=.9),context=s.request.context)
    s.advance(.1)
    if not blocked:
        s.advance(1.,blocked=False)
        assert s.core.status == FollowerStatus.RUNNING
        assert s.now-s.confirmed<60.
    else:
        s.advance(61.,hints=False)
        assert not s.core.avoid_active
        s.advance(.1)
        assert s.core.status == FollowerStatus.AVOIDING


@pytest.mark.parametrize('width,stop_distance', [(0.,10.),(2.,.7)])
def test_queue_recovery_cannot_bypass_width_or_stop_boundary(monkeypatch,width,stop_distance):
    s=Scenario(monkeypatch,width=width)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints[0].pose=Pose(stop_distance,0.)
    s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.advance(60.1)
    assert not s.core.avoid_active
    assert s.core.last_stagnation_reason == 'no_space'


def test_known_actor_state_is_cleared_when_front_opens_for_a_new_stop(monkeypatch):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class='robot',confidence=.9),context=s.request.context)
    s.advance(.1)
    assert s.core._advice_queue_actor
    s.advance(.1,blocked=False)
    assert not s.core._advice_queue_actor
    s.advance(.1)
    request=s.core.take_advice_request()
    assert request is not None
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class='unknown',confidence=.9),context=request.context)
    s.advance(60.1)
    assert s.core.status == FollowerStatus.AVOIDING


def test_localization_entering_queue_uses_original_stop_time_without_sticking(monkeypatch):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].pose=Pose(16.,0.)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class='unknown',confidence=.9),context=s.request.context)
    s.advance(.1)
    assert s.core.obstacle_wait_until==pytest.approx(s.confirmed+20.)
    s.core.update_pose(Pose(1.1,0.))
    s.advance(59.6)
    assert s.core.obstacle_wait_until==pytest.approx(s.confirmed+60.)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    s.advance(.4)
    assert s.core.status == FollowerStatus.AVOIDING


def test_route_section_defines_queue_wait_even_without_visual_queue_flag(monkeypatch):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class='person',confidence=.9),
                         context=s.request.context)
    s.advance(.1)
    assert s.core.obstacle_wait_until == pytest.approx(s.confirmed+60.)


@pytest.mark.parametrize('distance,expected', [(15.,60.),(15.01,20.),(160.,20.)])
def test_queue_wait_is_limited_to_configured_approach_distance(monkeypatch,distance,expected):
    s=Scenario(monkeypatch)
    s.core.route.waypoints[0].pose=Pose(distance,0.)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(distance+10.,0.),signal_stop=True))
    s.core.submit_advice(AdviceDecision(action='wait',obstacle_class='robot',confidence=.9),
                         context=s.request.context)
    s.advance(.1)
    assert s.core.obstacle_wait_until == pytest.approx(s.confirmed+expected)


def test_zero_approach_limit_uses_whole_section_before_queue_stop(monkeypatch):
    s=Scenario(monkeypatch)
    s.core.signal_queue_approach_distance_m=0.
    s.core.route.waypoints[0].pose=Pose(160.,0.)
    s.core.route.waypoints[0].line_stop=True
    s.core.route.waypoints.append(Waypoint('signal',Pose(170.,0.),signal_stop=True))
    assert s.core._signal_queue_stop_ahead_distance()==pytest.approx(160.)
