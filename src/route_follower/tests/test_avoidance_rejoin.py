"""回避後の復帰を経路順序・点数・累積距離で制限する。"""
import csv
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest

from route_follower.follower_core import FollowerCore, Pose, Route, Waypoint, FollowerStatus


def core():
    return FollowerCore(NS(info=lambda *args: None))


def route(points):
    return Route(1, [Waypoint(str(i), Pose(x, y)) for i, (x, y) in enumerate(points)])


def test_point_budget_excludes_a_later_spatially_nearer_parallel_leg():
    c = core()
    c.avoid_rejoin_max_distance_m = 100.
    r = route([(0, 0), (2, 0), (4, 0), (6, 0), (8, 0), (10, 0),
               (10, .2), (0, .2), (10, .2)])
    p = Pose(5., .18)
    assert c._decide_rejoin_index_after_avoidance(p, r, 0) == 3
    c.avoid_rejoin_max_waypoints = 8
    assert c._decide_rejoin_index_after_avoidance(p, r, 0) == 8


def test_fifth_following_waypoint_is_included():
    c = core()
    r = route([(i, 0) for i in range(10)])
    assert c._decide_rejoin_index_after_avoidance(Pose(4.9, .2), r, 0) == 5


def test_distance_budget_uses_cumulative_route_length_not_straight_distance():
    c = core()
    r = route([(0, 0), (10, 0), (10, 10)])
    # 終点への直線距離は14.14mだが、経路に沿うと20mなので15mの範囲外。
    assert c._decide_rejoin_index_after_avoidance(Pose(10, 8), r, 0) == 1
    c.avoid_rejoin_max_distance_m = 20.
    assert c._decide_rejoin_index_after_avoidance(Pose(10, 8), r, 0) == 2


@pytest.mark.parametrize('limit,expected', [(15., 3), (14.999999, 0)])
def test_distance_boundary_includes_the_target_endpoint(limit, expected):
    c = core()
    c.avoid_rejoin_max_distance_m = limit
    r = route([(0, 0), (5, 0), (10, 0), (15, 0), (20, 0)])
    assert c._decide_rejoin_index_after_avoidance(Pose(14.5, .5), r, 0) == expected


def test_opposite_direction_leg_is_excluded_even_inside_the_search_budget():
    c = core()
    c.avoid_rejoin_max_distance_m = 100.
    r = route([(0, 0), (4, 0), (8, 0), (8, 2), (4, 2), (0, 2)])
    assert c._decide_rejoin_index_after_avoidance(Pose(3, 1.7), r, 0) == 1


@pytest.mark.parametrize('flag', ['line_stop', 'signal_stop'])
def test_first_intervening_stop_is_retained(flag):
    c = core()
    r = route([(i*2, 0) for i in range(6)])
    setattr(r.waypoints[2], flag, True)
    assert c._decide_rejoin_index_after_avoidance(Pose(5.5, 1), r, 0) == 2
    setattr(r.waypoints[0], flag, True)
    assert c._decide_rejoin_index_after_avoidance(Pose(5.5, 1), r, 0) == 0


def test_no_forward_candidate_preserves_the_original_waypoint():
    c = core()
    r = route([(i*2, 0) for i in range(10)])
    assert c._decide_rejoin_index_after_avoidance(Pose(40, 1), r, 2) == 2


def test_budget_starts_at_current_index_and_handles_duplicate_points():
    c = core()
    r = route([(-100, 0), (-50, 0), (0, 0), (0, 0), (2, 0), (4, 0)])
    assert c._decide_rejoin_index_after_avoidance(Pose(3, .2), r, 2) == 5
    assert c._decide_rejoin_index_after_avoidance(Pose(3, .2), r, 5) == 5
    assert c._decide_rejoin_index_after_avoidance(Pose(3, .2), route([]), 0) == 0


@pytest.mark.parametrize('setting', ['avoid_rejoin_max_waypoints', 'avoid_rejoin_max_distance_m'])
def test_zero_budget_disables_skipping(setting):
    c = core()
    setattr(c, setting, 0)
    assert c._decide_rejoin_index_after_avoidance(Pose(3, .2), route([(0, 0), (4, 0)]), 0) == 0


@pytest.mark.parametrize('setting,value', [
    ('avoid_rejoin_max_waypoints', -1), ('avoid_rejoin_max_waypoints', 2.5),
    ('avoid_rejoin_max_waypoints', True), ('avoid_rejoin_max_distance_m', -1.),
    ('avoid_rejoin_max_distance_m', float('nan')), ('avoid_rejoin_max_distance_m', float('inf')),
])
def test_invalid_budgets_are_rejected_and_never_allow_unbounded_search(setting, value):
    c = core()
    setattr(c, setting, value)
    with pytest.raises(ValueError):
        c.validate_rejoin_parameters()
    assert c._decide_rejoin_index_after_avoidance(Pose(3, .2), route([(0, 0), (4, 0)]), 0) == 0


def test_budget_cannot_end_in_the_middle_of_a_long_segment():
    c = core()
    assert c._decide_rejoin_index_after_avoidance(Pose(1, 1), route([(0, 0), (20, 0)]), 0) == 0


def recorded_tsukuba_route():
    workspace = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(workspace/'src/geo_pose_converter'))
    from geo_pose_converter.geo_core import LlhPoint, llh_to_enu, load_projection_config_from_yaml
    directory = workspace/'src/route_planner/routes/tsukuba2026_5m'
    projection = load_projection_config_from_yaml(str(directory/'projection.yaml'))
    waypoints = []
    for filename in ('part1.csv', 'part2.csv'):
        with (directory/'fixed'/filename).open(newline='') as stream:
            for r in csv.DictReader(stream):
                p = llh_to_enu(LlhPoint(float(r['latitude']), float(r['longitude']),
                                       projection.origin_altitude), projection)
                waypoints.append(Waypoint(r['label'], Pose(p.x, p.y),
                    line_stop=r['line_is_stop'] == '1', signal_stop=r['signal_is_stop'] == '1'))
    return Route(101, waypoints)


def test_tsukuba_recorded_303_rejoins_304_instead_of_370():
    c = core()
    r = recorded_tsukuba_route()
    # 2026-11-07 12:40:13 JST、左回避完了時に記録されたmap座標。
    p = Pose(209.97052986586823, 47.86831982550825, .365)
    assert r.waypoints[303].label == 'WP0813'
    assert r.waypoints[370].label == 'E05'
    assert c._decide_rejoin_index_after_avoidance(p, r, 303) == 304


def test_completed_avoidance_publishes_the_bounded_rejoin_target():
    c = core()
    r = recorded_tsukuba_route()
    c.update_route(r)
    p = Pose(209.97052986586823, 47.86831982550825, .365)
    c.update_pose(p)
    c.tick()
    c.index = 303
    c.status = FollowerStatus.AVOIDING
    c.avoid_active = True
    c.avoid_subgoals.append(('avoid_forward_L', p))
    result = c.tick()
    assert result.state['status'] == 'RUNNING'
    assert c.index == 304 and not c.avoid_active
    assert result.target_pose == r.waypoints[304].pose


def test_ros_node_accepts_startup_limits_with_correct_types_and_rejects_live_changes():
    if importlib.util.find_spec('rclpy') is None:
        pytest.skip('ROS 2 environment required')
    script = '''
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterType
from route_follower.route_follower_node import RouteFollowerNode
rclpy.init(args=['--ros-args', '-r', '__ns:=/rejoin_parameter_test',
                '-p', 'avoid_rejoin_max_waypoints:=3', '-p', 'avoid_rejoin_max_distance_m:=7.0'])
node = RouteFollowerNode()
try:
    assert node.core.validate_rejoin_parameters() == (3, 7.0)
    assert node.describe_parameter('avoid_rejoin_max_waypoints').type == ParameterType.PARAMETER_INTEGER
    assert node.describe_parameter('avoid_rejoin_max_distance_m').type == ParameterType.PARAMETER_DOUBLE
    result = node.set_parameters([Parameter('avoid_rejoin_max_waypoints', value=4)])
    assert not result[0].successful
    assert node.core.validate_rejoin_parameters() == (3, 7.0)
finally:
    node.destroy_node()
    rclpy.shutdown()
'''
    env = dict(os.environ, ROS_DOMAIN_ID='193', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env['PYTHONPATH'] = str(Path(__file__).resolve().parents[1]) + os.pathsep + env.get('PYTHONPATH', '')
    result = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stdout + result.stderr
