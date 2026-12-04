"""待機列の再観測と、低頻度の最終回復をFollowerCoreへ組み込む。"""
from collections import deque
import json
import math
import time

from route_follower.recovery_core import local_point, world_point, validate_plan, recovery_route_indices, nearest_recovery_waypoint


RECOVERY_DEFAULTS = {
    'queue_recheck_interval_sec': 30.0,
    'recovery_enabled': True,
    'recovery_failure_threshold': 3,
    'recovery_no_space_sec': 60.0,
    'recovery_cooldown_sec': 60.0,
    'recovery_reply_timeout_sec': 30.0,
    'recovery_progress_timeout_sec': 30.0,
    'recovery_max_distance_m': 15.0,
    'recovery_robot_radius_m': .55,
}


class RecoveryBehavior:
    def _init_recovery(self):
        self.gpt_test_mode = False
        for name, value in RECOVERY_DEFAULTS.items():
            setattr(self, name, value)
        self._recovery_next_call = 0.0
        self._queue_next_check = 0.0
        self._navigation_status = None
        self._ground_grid = None
        self._ground_grid_time = None
        self._recovery_scan = None
        self._recovery_scan_time = None
        self._pose_received_time = None
        self._reset_recovery()

    def set_gpt_test_mode(self, enabled):
        """走行前・STOP待機・終了時だけ変更する、再起動で解除される試験設定。"""
        if self.status.name not in ('IDLE', 'WAITING_STOP', 'FINISHED'):
            return False, '走行前・STOP待機・走行完了時に切り替えてください。走行中は変更できません。'
        if enabled and (not self.use_ai_advice or not self.recovery_enabled):
            return False, 'AI助言と最終回復を有効にして起動してください。'
        self.gpt_test_mode = bool(enabled)
        return True, ('GPTテストモード：通常回避1回失敗でGPT経路へ移ります。'
                      if enabled else '通常モードへ戻しました。')

    def _reset_recovery(self):
        # 呼出間隔は経路差替えでも消さず、更新の連発でGPTを連呼させない。
        self._recovery_failures = 0
        self._recovery_no_space_since = None
        self._recovery_required = False
        self._recovery_active = False
        self._recovery_returning = False
        self._recovery_local_attempted = False
        self._recovery_local_wait_since = None
        self._recovery_segment_since = None
        self._recovery_request_data = None
        self._recovery_history = deque(maxlen=8)
        self._recovery_rejoin = None
        self._recovery_plan = []
        self._recovery_progress_since = None
        self._recovery_best_distance = math.inf
        self._recovery_episode_index = self.index
        self._advice_purpose = 'classify'
        self._queue_absent_confirmations = 0

    def validate_recovery_parameters(self):
        for name, default in RECOVERY_DEFAULTS.items():
            value = getattr(self, name)
            if isinstance(default, bool):
                if not isinstance(value, bool):
                    raise ValueError(f'{name} must be boolean')
            elif isinstance(default, int):
                if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                    raise ValueError(f'{name} must be a positive integer')
            elif not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')

    def update_recovery_scan(self, scan, observed_age=0.):
        with self._hint_lock:
            self._recovery_scan = scan
            self._recovery_scan_time = time.time()-observed_age if scan is not None else None

    def update_ground_support(self, grid, observed_age=0.):
        with self._hint_lock:
            self._ground_grid = grid
            self._ground_grid_time = time.time()-observed_age if grid is not None else None

    def update_navigation_status(self, state, observed_age=0.):
        with self._hint_lock:
            self._navigation_status = (state,time.time()-observed_age) if state else None

    def _recovery_obstacle_stopped(self):
        with self._hint_lock:
            report=self._navigation_status
        started=self._recovery_segment_since
        return (report is not None and report[0]=='obstacle_stop'
                and started is not None and time.time()-started >= 2.
                and report[1] >= started+.2 and 0 <= time.time()-report[1] <= .5
                and self._is_currently_stopped())

    def _fresh_ground(self):
        with self._hint_lock:
            grid, stamp = self._ground_grid, self._ground_grid_time
        return grid if stamp is not None and 0 <= time.time()-stamp <= .5 else None

    def _fresh_recovery_scan(self):
        with self._hint_lock:
            scan, stamp = self._recovery_scan, self._recovery_scan_time
        if (stamp is None or not 0 <= time.time()-stamp <= 1.0
                or self._pose_received_time is None or not 0 <= time.time()-self._pose_received_time <= 1.0):
            return None
        return scan

    def _remember_failed_maneuver(self, reason):
        if self.avoid_active:
            self._recovery_failures += 1
            self._recovery_history.append({
                'kind': 'recovery' if self._recovery_active else 'local',
                'reason': reason,
                'points_map': (list(self._recovery_plan) if self._recovery_active else
                               [[p.x,p.y] for _,p in self.avoid_subgoals]),
                'failed_target_map': [self.last_target.x,self.last_target.y] if self.last_target else None,
            })
        if self._recovery_active:
            self._recovery_required = True
            self._recovery_active = False
            self._recovery_local_wait_since = None
        self._recovery_progress_since = None

    def _note_no_space(self):
        if self._recovery_no_space_since is None:
            self._recovery_no_space_since = time.time()

    def _queue_actor_blocks_recovery(self):
        return self._advice_queue_actor and math.isfinite(self._signal_queue_stop_ahead_distance())

    def _queue_recheck_due(self):
        return (self.queue_recheck_interval_sec > 0 and self._advice_queue_actor
                and math.isfinite(self._signal_queue_stop_ahead_distance())
                and self._advice_stop_since is not None
                and time.time()-self._advice_stop_since >= self.signal_queue_wait_sec
                and time.time() >= self._queue_next_check and self._is_currently_stopped()
                and self._advice_hint_fresh() and self._get_hint_snapshot()[3]
                and self.status.name in ('WAITING_OBSTACLE', 'STAGNATION_DETECTED'))

    def _special_request(self):
        """呼出し権を取得する。失敗・サーバ不在も間隔に含める。"""
        if self._queue_recheck_due():
            self._queue_next_check = time.time()+self.queue_recheck_interval_sec
            return 'queue_recheck', json.dumps({'previous_observation': self._obstacle_observation,
                                               'elapsed_sec': time.time()-self._advice_stop_since})
        if (self.recovery_enabled and self._recovery_required and not self._recovery_active
                and self.status.name == 'WAITING_OBSTACLE'
                and time.time() >= self._recovery_next_call and self._is_currently_stopped()
                and self._pose_received_time is not None
                and 0 <= time.time()-self._pose_received_time <= 1.
                and self._advice_hint_fresh()
                and self._get_hint_snapshot()[3] and not self._queue_actor_blocks_recovery()):
            self._recovery_next_call = time.time()+self.recovery_cooldown_sec
            self._recovery_request_data = self._build_recovery_context()
            return 'recovery', json.dumps(self._recovery_request_data, allow_nan=False)
        return None

    def _build_recovery_context(self):
        pose = self.current_pose
        origin = (pose.x, pose.y, pose.yaw)
        candidates, corridor = [], []
        wp = self.route.waypoints[self.index]
        # ルート先頭では既存の進行方向を延長し、観測された後方空間も候補にできる。
        if self.index:
            previous = self.route.waypoints[self.index-1]
            x, y = local_point((previous.pose.x, previous.pose.y), origin)
            corridor.append({'x': x, 'y': y, 'left': self._positive_clearance(previous.left_open), 'right': self._positive_clearance(previous.right_open)})
        else:
            corridor.append({'x': -1.0, 'y': 0.0, 'left': self._positive_clearance(wp.left_open), 'right': self._positive_clearance(wp.right_open)})
        indices = recovery_route_indices(self.route.waypoints,self.index,origin[:2],
                                         min(5, self.avoid_rejoin_max_waypoints),self.recovery_max_distance_m)
        for index in indices:
            item = self.route.waypoints[index]
            x, y = local_point((item.pose.x, item.pose.y), origin)
            point = {'index': index, 'label': item.label, 'x': x, 'y': y,
                     'left': self._positive_clearance(item.left_open),
                     'right': self._positive_clearance(item.right_open),
                     'stop': item.line_stop or item.signal_stop}
            candidates.append(point)
            corridor.append(point)
            if point['stop']:
                break
        scan = self._fresh_recovery_scan()
        rays = []
        if scan:
            stride = max(1, len(scan.ranges)//180)
            for i in range(0, len(scan.ranges), stride):
                value = scan.ranges[i]
                rays.append([round(scan.angle_min+i*scan.angle_increment,4),
                             min(value,scan.range_max) if value > scan.range_min else None])
        ground = self._fresh_ground()
        support = None
        if ground:
            # 通過可能な車体中心セルを行ごとの連続区間へ圧縮する。未観測を補間しない。
            runs=[]
            for row in range(ground.height):
                begin=None
                for col in range(ground.width+1):
                    free=col < ground.width and ground.cells[row*ground.width+col] == 0
                    if free and begin is None:
                        begin=col
                    elif not free and begin is not None:
                        runs.append([row,begin,col-1]);begin=None
            gx,gy=local_point(ground.origin[:2],origin)
            support={'resolution':ground.resolution,'origin':[gx,gy,ground.origin[2]-origin[2]],
                     'width':ground.width,'height':ground.height,'free_runs':runs}
        history = []
        for item in self._recovery_history:
            history.append({**item, 'points_local': [local_point(p, origin) for p in item.get('points_map', [])]})
        context = {'frame': 'request_base_link', 'origin_map': origin,
                'route_version': self.route_version, 'waypoint_index': self.index,
                'max_distance_m': self.recovery_max_distance_m,
                'robot_radius_m': self.recovery_robot_radius_m,
                'rejoin_candidates': candidates, 'corridor': corridor,
                'signal_queue': math.isfinite(self._signal_queue_stop_ahead_distance()),
                'failure_count': self._recovery_failures, 'failed_attempts': history,
                'allow_outside_corridor': True, 'ground_support': support,
                'terrain_precheck': False, 'return_on_obstacle_stop': True,
                'local_avoidance_before_return': {'max_attempts': 1, 'left_m': .5, 'right_m': .5},
                'scan_rays_angle_range': rays, 'scan_origin_map': scan.pose if scan else None,
                'scan_offset_x_m': scan.offset_x if scan else 0.,
                'stop_elapsed_sec': max(0., time.time()-(self._advice_stop_since or time.time()))}
        return context

    def _consume_special_result(self):
        if self._advice_purpose == 'classify':
            return
        if self._advice_inflight:
            limit = self.recovery_reply_timeout_sec if self._advice_purpose == 'recovery' else self.advice_wait_limit_sec
            if self._advice_request_time is not None and time.time()-self._advice_request_time >= limit:
                self.submit_advice(None, 'timeout', self.advice_request_context)
            else:
                return
        decision = self._take_advice_for_current_waypoint()
        purpose = self._advice_purpose
        self._advice_purpose = 'classify'
        if purpose == 'queue_recheck':
            absent = (decision is not None and decision.confidence >= .5
                      and decision.obstacle_class in ('cone','pole','grass','fixed')
                      and decision.previous_actor_absent and not decision.nearby_actor_possible
                      and not decision.is_moving)
            self._queue_absent_confirmations = self._queue_absent_confirmations+1 if absent else 0
            if self._queue_absent_confirmations >= 2:
                self._advice_queue_actor = False
                self._advice_episode_done = False
                self.last_stagnation_reason = 'queue_actor_departed'
            return
        self._discard_advice()
        reason = self._advice_failure_reason or 'recovery_unavailable'
        if decision is not None:
            reason = self._accept_recovery(decision.recovery_plan_json)
            if not reason:
                return
        self.last_stagnation_reason = reason
        self._recovery_history.append({'kind': 'recovery', 'reason': reason,
                                      'proposal': decision.recovery_plan_json[:2048] if decision else ''})

    def _accept_recovery(self, text):
        context = self._recovery_request_data
        if context is None or context['route_version'] != self.route_version or context['waypoint_index'] != self.index:
            return 'recovery_context_changed'
        if self._queue_actor_blocks_recovery() or not self._is_currently_stopped():
            return 'recovery_not_stopped_or_queue'
        if self._is_road_blocked_sustained():
            return 'recovery_road_blocked'
        if math.dist(context['origin_map'][:2], (self.current_pose.x,self.current_pose.y)) > .2:
            return 'recovery_pose_changed'
        try:
            payload = json.loads(text)
        except (TypeError,ValueError):
            return 'recovery_schema'
        points, reason = validate_plan(payload, context)
        if reason:
            return reason
        positions = [world_point(point, context['origin_map']) for point in points]
        cls = type(self.current_pose)
        goals = [cls(x,y,math.atan2(y-a[1],x-a[0])) for a,(x,y) in zip(
            [(self.current_pose.x,self.current_pose.y)]+positions[:-1],positions)]
        if self._avoidance_crosses_pending_stop(self.route.waypoints[self.index],self.current_pose,tuple(goals)):
            return 'recovery_stop_boundary'
        # 失敗した経路の再提出は、周辺観測が変わっていてもこの停止場面では繰り返さない。
        if any(item.get('kind') == 'recovery' and item.get('points_map')
               and len(item['points_map']) == len(positions)
               and all(math.dist(a,b) < .2 for a,b in zip(item['points_map'],positions))
               for item in self._recovery_history):
            return 'recovery_repeated_plan'
        self._discard_advice()
        self._recovery_active = True
        self._recovery_returning = False
        self._recovery_local_attempted = False
        self._recovery_local_wait_since = None
        self._recovery_segment_since = time.time()
        self._recovery_rejoin = payload['rejoin_index']
        self._recovery_plan = positions
        self.avoid_subgoals = deque((f'recovery_{i+1}',p) for i,p in enumerate(goals))
        self.avoid_active = True
        self._obstacle_retry_pending = False
        self._recovery_no_space_since = None
        self.avoid_attempt_count += 1
        self.avoid_plan_sequence += 1
        self.avoid_plan_version, self.avoid_plan_index = self.route_version, self.index
        self.avoid_selected_side = 'recovery'
        self.avoid_selected_offset_m = 0.
        self.last_target = goals[0]
        self.status = type(self.status).AVOIDING
        self._recovery_progress_since = time.time()
        self._recovery_best_distance = self._euclid_xy(self.current_pose,goals[0])
        self.last_stagnation_reason = 'recovery_executing'
        return ''

    def _return_from_recovery_obstacle(self, reason='recovery_obstacle_stop'):
        self._recovery_local_wait_since = None
        context=self._recovery_request_data
        if (context is None or context['route_version'] != self.route_version
                or context['waypoint_index'] != self.index):
            return self._retry_obstacle('recovery_return_context_changed')
        indices=[p['index'] for p in context['rejoin_candidates']]
        index=nearest_recovery_waypoint(self.route.waypoints,indices,
                                       (self.current_pose.x,self.current_pose.y))
        if index is None:
            return self._retry_obstacle('recovery_return_unavailable')
        self._remember_failed_maneuver(reason)
        self._recovery_active = True
        self._recovery_returning = True
        self._recovery_rejoin = index
        goal=self.route.waypoints[index].pose
        self.avoid_subgoals=deque([('recovery_return',goal)])
        self.avoid_active=True
        self._obstacle_retry_pending=False
        self.last_target=goal
        self.avoid_plan_sequence+=1
        self.avoid_selected_side='recovery'
        self._recovery_segment_since=time.time()
        self._recovery_progress_since=time.time()
        self._recovery_best_distance=self._euclid_xy(self.current_pose,goal)
        self.status=type(self.status).AVOIDING
        self.last_stagnation_reason='recovery_returning'
        return self._recovery_output()

    def _wait_for_recovery_local_avoidance(self):
        """GPT案を保持し、停止確認後の短い待機から一度だけ通常回避へ進む。"""
        self._recovery_local_wait_since = time.time()
        self.status = type(self.status).WAITING_OBSTACLE
        self.last_stagnation_reason = 'recovery_local_wait'
        return self._recovery_output()

    def _tick_recovery_local_wait(self, blocked, enough):
        elapsed = time.time()-self._recovery_local_wait_since
        fresh = (enough and self._advice_hint_fresh()
                 and self._pose_received_time is not None
                 and 0 <= time.time()-self._pose_received_time <= 1.)
        if fresh and not blocked:
            self._recovery_local_wait_since = None
            self.status = type(self.status).AVOIDING
            self._restart_recovery_segment()
            return self._recovery_output()
        if elapsed >= self.recovery_progress_timeout_sec and not fresh:
            self._recovery_local_wait_since = None
            return self._retry_obstacle('recovery_local_sensor_timeout')
        if elapsed < self.avoidance_retry_wait_sec or not fresh or not self._is_currently_stopped():
            return self._recovery_output()
        from route_follower.follower_core import Waypoint
        remaining = deque(self.avoid_subgoals)
        target = Waypoint('recovery_local', remaining[0][1], left_open=.5, right_open=.5)
        _, left, right, _ = self._get_hint_snapshot()
        self._recovery_local_attempted = True
        self._recovery_local_wait_since = None
        if not self._start_avoidance_sequence(target, self.current_pose, left, right,
                                              record_replaced_failure=False):
            return self._return_from_recovery_obstacle('recovery_local_no_space')
        self.avoid_subgoals = deque((f'recovery_local_{i}',p)
                                   for i,(_,p) in enumerate(self.avoid_subgoals))
        self.avoid_subgoals.extend(remaining)
        self.status = type(self.status).AVOIDING
        self._restart_recovery_segment()
        return self._recovery_output()

    def _restart_recovery_segment(self):
        self.last_target = self.avoid_subgoals[0][1]
        self._recovery_segment_since = time.time()
        self._recovery_progress_since = time.time()
        self._recovery_best_distance = self._euclid_xy(self.current_pose,self.last_target)
        self.last_stagnation_reason = ('recovery_local_avoiding'
            if self.avoid_subgoals[0][0].startswith('recovery_local_') else 'recovery_executing')

    def _tick_recovery(self, blocked, enough):
        """通常の分岐より先に最終回復を扱う。Noneなら通常の制御を続ける。"""
        if (not self._recovery_active and self.route and self.current_pose
                and self._euclid_xy(self.current_pose,self.route.waypoints[self.index].pose) < self.arrival_threshold):
            if self._recovery_required:
                self._discard_advice()
                self._reset_recovery()
            return None
        self._consume_special_result()
        eligible = self.status.name in ('RUNNING','AVOIDING','STAGNATION_DETECTED','WAITING_OBSTACLE')
        if not eligible or not self.use_ai_advice or not self.recovery_enabled:
            return None
        if self._recovery_episode_index != self.index and not self._recovery_active:
            self._reset_recovery()
        if self._recovery_active:
            if self._queue_actor_blocks_recovery() or self._is_road_blocked_sustained():
                self._recovery_local_wait_since = None
                return self._retry_obstacle('recovery_queue_or_road_blocked')
            if self._recovery_local_wait_since is not None:
                return self._tick_recovery_local_wait(blocked, enough)
            label, goal = self.avoid_subgoals[0]
            distance = self._euclid_xy(self.current_pose,goal)
            # 自由点では角を切り過ぎない。既存WPへの復帰は通常の到達判定を使う。
            arrival = min(self.arrival_threshold, .25) if len(self.avoid_subgoals) > 1 else self.arrival_threshold
            if distance < arrival:
                self.avoid_subgoals.popleft()
                if not self.avoid_subgoals:
                    self.index = self._recovery_rejoin
                    self.avoid_active = False
                    self.avoid_completed = True
                    self.status = type(self.status).RUNNING
                    self.last_target = self.route.waypoints[self.index].pose
                    self._reset_recovery()
                    self._advice_episode_done = False
                    self._advice_stop_since = None
                    return None
                _, goal = self.avoid_subgoals[0]
                distance = self._euclid_xy(self.current_pose,goal)
                self._recovery_best_distance = math.inf
                self._recovery_progress_since = time.time()
                self._recovery_segment_since = time.time()
                self.last_stagnation_reason = ('recovery_local_avoiding'
                    if self.avoid_subgoals[0][0].startswith('recovery_local_') else
                    'recovery_returning' if self._recovery_returning else 'recovery_executing')
            if self._recovery_obstacle_stopped():
                if self._recovery_returning:
                    return self._retry_obstacle('recovery_return_blocked')
                if not self._recovery_local_attempted:
                    return self._wait_for_recovery_local_avoidance()
                return self._return_from_recovery_obstacle('recovery_local_failed')
            if distance < self._recovery_best_distance-.15:
                self._recovery_best_distance = distance
                self._recovery_progress_since = time.time()
            if time.time()-self._recovery_progress_since >= self.recovery_progress_timeout_sec:
                if self.avoid_subgoals[0][0].startswith('recovery_local_'):
                    return self._return_from_recovery_obstacle('recovery_local_no_progress')
                return self._retry_obstacle('recovery_no_progress')
            self.last_target = goal
            self.status = type(self.status).AVOIDING
            return self._recovery_output()
        if enough and self._advice_hint_fresh() and not blocked:
            if self._recovery_required or self._recovery_no_space_since is not None:
                self._discard_advice()
                self._reset_recovery()
                self._obstacle_retry_pending = False
                self.status = type(self.status).RUNNING
            return None
        if self._queue_actor_blocks_recovery():
            return None
        if (self._recovery_failures >= (1 if self.gpt_test_mode else self.recovery_failure_threshold)
                or self._recovery_no_space_since is not None
                and time.time()-self._recovery_no_space_since >= self.recovery_no_space_sec):
            self._recovery_required = True
        if not self._recovery_required:
            return None
        if self._advice_purpose == 'classify':
            decision = self._advice_result
            if (decision is not None and decision.confidence >= .5
                    and (decision.obstacle_class in ('person','robot') or decision.nearby_actor_possible)
                    and math.isfinite(self._signal_queue_stop_ahead_distance())):
                self._advice_queue_actor = True
                return None
            self._discard_advice()
        if self.avoid_active:
            self._remember_failed_maneuver('recovery_escalation')
            self.avoid_active = False
            self.avoid_subgoals.clear()
        self.status = type(self.status).WAITING_OBSTACLE
        if self._advice_purpose != 'recovery':
            self.last_stagnation_reason = 'recovery_cooldown' if time.time() < self._recovery_next_call else 'recovery_ready'
        return self._recovery_output()

    def _recovery_output(self):
        from route_follower.follower_core import FollowerOutput
        return FollowerOutput(self.last_target,self._make_state_dict())
