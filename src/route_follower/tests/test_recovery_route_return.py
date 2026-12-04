"""最終回復の復帰先をルート順・進行区間で固定し、近接する往復路を取り違えない。"""
import math
from route_follower.follower_core import Waypoint,Pose
from route_follower.recovery_core import recovery_route_indices,nearest_recovery_waypoint


def route(points):
    return [Waypoint(str(i),Pose(x,y)) for i,(x,y) in enumerate(points)]


def test_outbound_candidates_stop_before_turnaround_and_close_return_leg():
    w=route([(0,0),(5,0),(10,0),(10,.2),(5,.2),(0,.2)])
    allowed=recovery_route_indices(w,1,(1,0),5,30.)
    assert allowed==[1,2]
    assert nearest_recovery_waypoint(w,allowed,(5,.19))==1


def test_inbound_candidates_do_not_jump_back_to_outbound_same_label():
    w=route([(0,0),(5,0),(10,0),(10,.2),(5,.2),(0,.2)])
    w[1].label=w[4].label='shared'
    allowed=recovery_route_indices(w,4,(7,.2),5,30.)
    assert allowed==[4,5]
    assert nearest_recovery_waypoint(w,allowed,(5,.01))==4


def test_same_coordinate_revisit_is_a_different_route_entry():
    w=route([(0,0),(5,0),(10,0),(5,0),(0,0)])
    assert recovery_route_indices(w,1,(1,0),5,30.)==[1]
    assert recovery_route_indices(w,3,(8,0),5,30.)==[3,4]


def test_curved_turnaround_does_not_reach_opposite_direction():
    w=route([(0,0),(4,0),(6,1),(6,3),(4,4),(0,4)])
    allowed=recovery_route_indices(w,1,(1,0),5,30.)
    assert allowed==[1,2]
    assert nearest_recovery_waypoint(w,allowed,(4,3.9)) in (1,2)


def test_candidate_window_ends_at_first_unreleased_stop():
    w=route([(0,0),(3,0),(6,0),(9,0)])
    w[2].line_stop=True
    assert recovery_route_indices(w,1,(1,0),5,30.)==[1,2]
    assert nearest_recovery_waypoint(w,[1,2],(9,0))==2


def test_candidate_window_is_bounded_by_route_distance_and_count():
    w=route([(i*3.,0) for i in range(10)])
    assert recovery_route_indices(w,1,(0,0),2,30.)==[1,2,3]
    assert recovery_route_indices(w,1,(0,0),8,7.)==[1,2]
    assert recovery_route_indices(w,1,(100,0),5,15.)==[]


def test_waypoint_yaw_is_not_used_as_travel_direction():
    w=route([(0,0),(3,0),(6,0)])
    for p in w:p.pose.yaw=math.pi
    assert recovery_route_indices(w,1,(1,0),5,15.)==[1,2]


def test_nearest_tie_preserves_earlier_route_entry():
    w=route([(0,0),(4,0),(8,0)])
    assert nearest_recovery_waypoint(w,[1,2],(6,0))==1
