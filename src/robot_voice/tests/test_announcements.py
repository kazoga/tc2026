import math
import pytest
from robot_voice.announcement_core import Announcement, AnnouncementEngine, SpeechQueue, distance_words


class Scenario:
    def __init__(self, waypoints=False):
        self.engine = AnnouncementEngine(waypoints)
        self.now = 10.
        self.drive = dict(mode='autonomous', source='autonomous', linear=0., angular=0.)
        self.odom = dict(linear=0., angular=0.)
        self.navigation = dict(state='tracking', reason='')
        self.follower = dict(state='RUNNING', index=11, label='12', version=1)

    def tick(self, dt=.1):
        self.now += dt
        for name in ('drive', 'odom', 'navigation', 'follower'):
            self.engine.update(name, getattr(self, name), self.now)
        return self.engine.tick(self.now)

    def moving(self):
        self.navigation['state'] = 'tracking'
        self.drive['linear'] = self.odom['linear'] = .4
        self.tick()
        return self.tick(.25)

    def stop(self):
        self.drive['linear'] = self.odom['linear'] = 0.
        self.navigation['state'] = 'obstacle_stop'
        return self.tick()

    def plan(self, identity='a', phase='active', side='right', distance=.5, source='route_follower'):
        self.engine.update_avoidance(dict(source=source, plan_id=identity, phase=phase,
                                          side=side, distance=distance), self.now)


def texts(events):
    return [event.text for event in events]


@pytest.mark.parametrize('distance,words', [(.5, '50センチ'), (.54, '50センチ'),
    (.55, '60センチ'), (.99, '1メートル'), (1.24, '1.2メートル'),
    (0, None), (-1, None), (math.nan, None), (math.inf, None)])
def test_distance_rounding(distance, words):
    assert distance_words(distance) == words


def test_obstacle_clears_without_avoidance_announces_actual_resume_once():
    s = Scenario(); s.tick()
    assert texts(s.moving()) == ['走行を開始します']
    stop = s.stop()
    assert texts(stop) == ['障害物のため停止します']
    assert s.tick() == []
    s.navigation['state'] = 'tracking'
    assert s.tick() == []  # clear obstacle alone does not mean moving
    assert not s.engine.valid(stop[0], s.now)
    s.drive['linear'] = .4
    assert s.tick() == []  # command without odometry is insufficient
    assert texts(s.moving()) == ['走行を再開します']
    assert s.tick() == []


@pytest.mark.parametrize('block', ['waiting_input', 'input_stale', 'road_blocked', 'target_reached'])
def test_another_stop_reason_blocks_resume(block):
    s = Scenario(); s.tick(); s.moving(); s.stop()
    s.navigation['state'] = block
    s.drive['linear'] = s.odom['linear'] = .4
    s.tick()
    assert '走行を再開します' not in texts(s.tick(.4))


def test_manual_and_stale_inputs_cannot_announce_resume():
    s = Scenario(); s.tick(); s.stop()
    s.drive['mode'] = 'manual'
    assert texts(s.moving()) == []
    s.drive['mode'] = 'autonomous'; s.stop()
    s.drive['linear'] = s.odom['linear'] = .4
    s.navigation['state'] = 'tracking'
    s.tick()
    assert '走行を再開します' not in texts(s.engine.tick(s.now+2.))


def test_avoidance_side_distance_change_cancel_completion_and_no_duplicate_resume():
    s = Scenario(); s.tick(); s.moving(); s.stop()
    s.plan()
    active = s.tick()
    assert texts(active) == ['右へ約50センチ回避します']
    assert s.tick() == []
    s.plan(identity='b', side='left', distance=1.2)
    changed = s.tick()
    assert texts(changed) == ['左へ約1.2メートルに変更します']
    assert not s.engine.valid(active[0], s.now)
    assert texts(s.moving()) == []
    s.plan(identity='b', phase='completed')
    assert texts(s.tick()) == ['回避を終了しました']
    assert s.tick() == []
    s.plan(identity='c', phase='active')
    active = s.tick()
    s.plan(identity='c', phase='cancelled')
    assert s.tick() == []
    assert not s.engine.valid(active[0], s.now)


def test_waiting_resume_survives_delay_until_odometry_moves():
    s = Scenario(); s.tick(); s.moving()
    s.follower['state'] = 'WAITING_STOP'
    s.engine.update('route', {'signal_indices': [11]}, s.now)
    s.drive['linear'] = s.odom['linear'] = 0.
    assert texts(s.tick()) == ['信号待ちです']
    s.follower['state'] = 'RUNNING'
    assert s.tick() == []
    assert texts(s.moving()) == ['走行を再開します']


def test_waypoints_default_off_toggle_latest_only_and_no_prefix():
    s = Scenario()
    assert s.tick() == []
    s.engine.set_waypoints(True)
    first = s.tick()
    assert texts(first) == ['12']
    assert s.tick() == []
    s.follower.update(index=12, label='13')
    second = s.tick()
    queue = SpeechQueue()
    queue.offer(first[0]); queue.offer(second[0])
    assert queue.take(s.now, s.engine.valid) == second[0]
    s.engine.set_waypoints(False)
    assert not s.engine.valid(second[0], s.now)
    s.engine.set_waypoints(True)
    assert texts(s.tick()) == ['13']
    s.follower['label'] = 'goal'
    assert s.tick() == []


def test_priority_and_stale_queue():
    s = Scenario(waypoints=True)
    wp = s.tick()[0]
    stop = s.stop()[0]
    queue = SpeechQueue(); queue.offer(wp); queue.offer(stop)
    assert queue.take(s.now, s.engine.valid) == stop
    s.follower['label'] = '14'; s.tick()
    assert queue.take(s.now, s.engine.valid) is None
    queue.offer(Announcement('test', 'テスト', s.now-1, ('test',)))
    assert queue.take(s.now, s.engine.valid) is None


def test_clock_debounce_recovery_and_no_motion_side_effect():
    s = Scenario(); s.tick(); s.moving()
    def clock(ready, dt):
        s.engine.update('clock', {'ready': ready}, s.now+dt)
        return s.tick(dt)
    assert clock(True, .1) == []
    assert clock(True, 5.1) == []  # no initial recovery
    assert clock(False, .1) == []
    assert clock(False, 2.) == []
    assert texts(clock(False, 1.1)) == ['時刻同期が未成立です']
    assert s.engine.moving(s.now)
    assert clock(True, .1) == []
    assert clock(True, 4.) == []
    assert texts(clock(True, 1.1)) == ['時刻同期が復旧しました']


def test_fault_debounce_and_repeated_ticks_quiet():
    s = Scenario(); s.tick(); s.moving()
    s.navigation.update(state='input_stale', reason='pose,odom')
    assert s.tick() == []
    assert texts(s.tick(3.1)) == ['位置情報が途絶えました']
    assert s.tick(10.) == []


def test_arrival_and_manual_mode_changes_once():
    s = Scenario(); s.tick(); s.moving()
    s.follower['state'] = 'FINISHED'
    assert texts(s.tick()) == ['目的地に到着しました']
    assert s.tick() == []
    s.drive['mode'] = 'manual'
    assert texts(s.tick()) == ['手動操作です']
    assert s.tick() == []


def test_attach_during_motion_does_not_announce_new_start():
    s = Scenario()
    assert s.moving() == []


def test_non_finite_motion_cannot_confirm_resume():
    s = Scenario(); s.tick(); s.stop()
    s.navigation['state'] = 'tracking'
    s.drive['linear'] = .4; s.odom['linear'] = math.inf
    s.tick()
    assert s.tick(.3) == []
