"""Japanese announcements from fresh control state. No ROS or actuator access."""
from dataclasses import dataclass
import math
import re


@dataclass(frozen=True)
class Announcement:
    key: str
    text: str
    expires: float
    guard: tuple

    @property
    def is_waypoint(self):
        return self.key == 'waypoint'


def distance_words(value):
    if not math.isfinite(value) or value <= 0:
        return None
    decimetres = max(1, int(math.floor(value * 10 + .5)))
    return (f'{decimetres * 10}センチ' if decimetres < 10 else
            f'{decimetres / 10:g}メートル')


class AnnouncementEngine:
    def __init__(self, announce_waypoints=False):
        self.announce_waypoints = announce_waypoints
        self.samples = {}
        self.avoidance = {}
        self.previous_mode = None
        self.previous_follower = None
        self.was_moving = None
        self.ever_moved = False
        self.obstacle_pending = False
        self.waiting_pending = False
        self.moving_since = None
        self.avoidance_finished_at = float('-inf')
        self.last_waypoint = None
        self.seen_plans = {}
        self.stability = {}

    def update(self, name, data, now):
        self.samples[name] = (dict(data), now)

    def update_avoidance(self, data, now):
        if data.get('source') and data.get('plan_id'):
            self.avoidance[data['source']] = (dict(data), now)

    def sample(self, name, now, timeout=1.5):
        data, received = self.samples.get(name, ({}, float('-inf')))
        return data if 0 <= now - received <= timeout else {}

    def automatic(self, now):
        return self.sample('drive', now).get('mode') == 'autonomous'

    def moving(self, now):
        drive = self.sample('drive', now)
        odom = self.sample('odom', now)
        nav = self.sample('navigation', now)
        follower = self.sample('follower', now)
        return bool(drive.get('mode') == 'autonomous' and drive.get('source') == 'autonomous'
                    and follower.get('state') in ('RUNNING', 'AVOIDING')
                    and nav.get('state') == 'tracking'
                    and math.isfinite(drive.get('linear', 0.))
                    and math.isfinite(odom.get('linear', 0.))
                    and abs(drive.get('linear', 0.)) > .03
                    and abs(odom.get('linear', 0.)) > .03)

    def waypoint(self, now):
        state = self.sample('follower', now)
        label = str(state.get('label', ''))
        if (not self.automatic(now) or state.get('state') != 'RUNNING'
                or not re.fullmatch(r'[0-9]{1,9}', label)):
            return None
        return (state.get('index'), label)

    def set_waypoints(self, enabled):
        if self.announce_waypoints != enabled:
            self.announce_waypoints = enabled
            self.last_waypoint = None

    def _settled_change(self, name, value, now, delay):
        previous, since, announced = self.stability.get(name, (object(), now, object()))
        if value != previous:
            previous, since = value, now
        changed = now - since >= delay and value != announced
        if changed:
            announced = value
        self.stability[name] = (previous, since, announced)
        return changed

    def tick(self, now):
        events = []
        def emit(key, text, guard, ttl=5.):
            events.append(Announcement(key, text, now + ttl, guard))
        drive = self.sample('drive', now)
        nav = self.sample('navigation', now)
        follower = self.sample('follower', now)
        automatic = self.automatic(now)
        mode = drive.get('mode')
        mode_changed = mode is not None and self.previous_mode is not None and mode != self.previous_mode
        if mode_changed:
            emit('mode', '手動操作です' if mode == 'manual' else '自律走行です', ('mode', mode))
            self.obstacle_pending = False
            self.waiting_pending = False
            self.last_waypoint = None
        if mode is not None:
            self.previous_mode = mode

        obstacle = automatic and nav.get('state') in ('obstacle_stop', 'road_blocked')
        if obstacle and not self.obstacle_pending:
            self.obstacle_pending = True
            emit('motion', '障害物のため停止します', ('obstacle',))

        ended_avoidance = False
        active_plan = any(plan.get('phase') == 'active' and now - received <= 3.
                          for plan, received in self.avoidance.values())
        for source, (plan, received) in self.avoidance.items():
            if now - received > 3. or not automatic:
                continue
            identity = plan['plan_id']
            phase = plan.get('phase')
            previous = self.seen_plans.get(source)
            if phase == 'active' and previous != (identity, phase):
                side = {'left': '左', 'right': '右'}.get(plan.get('side'))
                distance = distance_words(float(plan.get('distance', 0.)))
                if side and distance:
                    verb = 'に変更します' if previous and previous[1] == 'active' else '回避します'
                    emit('avoidance', f'{side}へ約{distance}{verb}',
                         ('avoidance', source, identity, phase))
            elif phase == 'completed' and previous == (identity, 'active') and not active_plan:
                ended_avoidance = True
                self.avoidance_finished_at = now
                emit('avoidance', '回避を終了しました',
                     ('avoidance', source, identity, phase))
            self.seen_plans[source] = (identity, phase)

        moving = self.moving(now)
        if self.was_moving is None and moving:
            # Attaching the optional speaker during a run is not a new start.
            self.ever_moved = True
        if not moving:
            self.moving_since = None
        elif self.moving_since is None:
            self.moving_since = now
        moving = moving and now - self.moving_since >= .2
        if moving:
            if self.obstacle_pending:
                if (not active_plan and not ended_avoidance and not mode_changed
                        and now - self.avoidance_finished_at > 2.):
                    emit('motion', '走行を再開します', ('moving',))
                self.obstacle_pending = False
            elif self.was_moving is False and not self.ever_moved and not mode_changed:
                emit('motion', '走行を開始します', ('moving',))
            elif self.waiting_pending and not mode_changed:
                emit('motion', '走行を再開します', ('moving',))
            self.waiting_pending = False
            self.ever_moved = True
        if drive and self.sample('odom', now):
            self.was_moving = moving

        state = follower.get('state')
        if automatic and state == 'WAITING_STOP' and self.previous_follower != state:
            self.waiting_pending = True
            route = self.sample('route', now, timeout=3600.)
            signal_indices = route.get('signal_indices', ())
            text = '信号待ちです' if follower.get('index') in signal_indices else '停止地点で待機します'
            emit('waiting', text, ('follower', 'WAITING_STOP'))
        if state == 'FINISHED' and self.previous_follower not in (None, 'FINISHED'):
            emit('arrival', '目的地に到着しました', ('follower', 'FINISHED'))
            self.ever_moved = False
            self.obstacle_pending = False
            self.waiting_pending = False
        if state:
            self.previous_follower = state

        waypoint = self.waypoint(now)
        if self.announce_waypoints and waypoint is not None and waypoint != self.last_waypoint:
            self.last_waypoint = waypoint
            emit('waypoint', str(int(waypoint[1])), ('waypoint', waypoint), ttl=3.)

        fault = ''
        if automatic and nav.get('state') == 'input_stale':
            fault = ('位置情報が途絶えました' if 'pose' in nav.get('reason', '') else
                     'センサー情報が途絶えました')
        elif self.previous_mode == 'autonomous' and self.ever_moved and (not drive or not nav):
            fault = '走行状態を取得できません'
        if self._settled_change('fault', fault, now, 3.) and fault:
            emit('fault', fault, ('stable', 'fault', fault))

        clock = self.sample('clock', now, 4.)
        if clock and clock.get('enabled', True):
            value = clock.get('ready')
            if self._settled_change('clock', value, now, 5. if value is True else 3.):
                text = {False: '時刻同期が未成立です', True: '時刻同期が復旧しました',
                        None: '時刻同期の状態を取得できません'}[value]
                # No initial "recovered" announcement when the clock was always healthy.
                if value is not True or self.samples.get('clock_alerted'):
                    emit('clock', text, ('clock', value), ttl=10.)
                if value is not True:
                    self.samples['clock_alerted'] = ({}, now)
        return events

    def valid(self, event, now):
        if now > event.expires:
            return False
        kind, *args = event.guard
        if kind == 'obstacle':
            return (self.automatic(now) and
                    self.sample('navigation', now).get('state') in ('obstacle_stop', 'road_blocked'))
        if kind == 'moving':
            return self.moving(now)
        if kind == 'mode':
            return self.sample('drive', now).get('mode') == args[0]
        if kind == 'follower':
            return self.sample('follower', now).get('state') == args[0]
        if kind == 'waypoint':
            return self.announce_waypoints and self.waypoint(now) == args[0]
        if kind == 'avoidance':
            plan, received = self.avoidance.get(args[0], ({}, float('-inf')))
            return (self.automatic(now) and now - received <= 3. and
                    (plan.get('plan_id'), plan.get('phase')) == tuple(args[1:]))
        if kind == 'clock':
            clock = self.sample('clock', now, 4.)
            return bool(clock) and clock.get('ready') == args[0]
        if kind == 'stable':
            return self.stability.get(args[0], (None,))[0] == args[1]
        return kind == 'test'


class SpeechQueue:
    """Latest per category, FIFO within each of two groups: other speech, then numbers."""
    def __init__(self):
        self.pending = {}

    def offer(self, event):
        # A replacement is a new arrival, not the position of the obsolete event.
        self.pending.pop(event.key, None)
        self.pending[event.key] = event
        if len(self.pending) > 12:
            discard = max(self.pending.values(), key=lambda item: item.is_waypoint)
            self.pending.pop(discard.key)

    def take(self, now, valid):
        self.pending = {key: event for key, event in self.pending.items() if valid(event, now)}
        if not self.pending:
            return None
        # dict preserves arrival order; min preserves that order for equal keys.
        event = min(self.pending.values(), key=lambda item: item.is_waypoint)
        self.pending.pop(event.key)
        return event
