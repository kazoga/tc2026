"""ROS通信を起動せず受信時刻・座標系・車体余裕の境界を確認する。"""
from types import SimpleNamespace as NS
import pytest
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from route_follower.route_follower_node import RouteFollowerNode


def harness():
    received=[]
    pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp.sec=99
    pose.header.stamp.nanosec=800000000;pose.pose.orientation.w=1.
    node=NS(target_frame='map',_latest_pose_stamped=pose,
            get_clock=lambda:NS(now=lambda:NS(nanoseconds=100000000000)),
            get_parameter=lambda key:NS(value='laser' if key=='recovery_scan_frame' else .075),
            _yaw_from_quat=lambda q:RouteFollowerNode._yaw_from_quat(None,q),
            core=NS(recovery_robot_radius_m=.2,
                    update_ground_support=lambda value,**kw:received.append((value,kw)),
                    update_recovery_scan=lambda value,**kw:received.append((value,kw))))
    return node,received


@pytest.mark.parametrize('invalid', ['', 'stale', 'frame', 'quaternion'])
def test_ground_boundary_preserves_observation_age_and_inflates(invalid):
    node,received=harness();msg=OccupancyGrid()
    msg.header.frame_id='map';msg.header.stamp.sec=99;msg.header.stamp.nanosec=800000000
    msg.info.origin.orientation.w=1.;msg.info.resolution=.1
    msg.info.width=msg.info.height=20;msg.data=[0]*400
    if invalid=='stale':msg.header.stamp.sec=98
    if invalid=='frame':msg.header.frame_id='odom'
    if invalid=='quaternion':msg.info.origin.orientation.w=0.
    RouteFollowerNode._on_ground_support(node,msg)
    grid,kw=received[-1]
    if invalid:assert grid is None
    else:
        assert kw['observed_age']==pytest.approx(.2)
        assert grid.supports((1.,1.)) and not grid.supports((.1,.1))


@pytest.mark.parametrize('invalid',['','stale','frame','skew'])
def test_scan_boundary_rejects_wrong_time_or_frame(invalid):
    node,received=harness();msg=LaserScan()
    msg.header.frame_id='laser';msg.header.stamp.sec=99;msg.header.stamp.nanosec=800000000
    msg.angle_min=-3.14;msg.angle_increment=.01;msg.range_min=.05;msg.range_max=20.
    msg.ranges=[20.]*630
    if invalid=='stale':msg.header.stamp.sec=98
    if invalid=='frame':msg.header.frame_id='other'
    if invalid=='skew':node._latest_pose_stamped.header.stamp.nanosec=300000000
    RouteFollowerNode._on_recovery_scan(node,msg)
    scan,kw=received[-1]
    if invalid:assert scan is None
    else:assert kw['observed_age']==pytest.approx(.2)


@pytest.mark.parametrize('field,value', [
    ('angle_min', float('nan')), ('angle_min', float('inf')),
    ('angle_increment', float('nan')), ('angle_increment', float('inf')),
    ('angle_increment', 0.), ('angle_increment', -.01),
    ('range_min', float('nan')), ('range_min', float('inf')),
    ('range_min', -.1), ('range_min', 20.),
    ('range_max', float('nan')), ('range_max', float('inf')),
    ('range_max', 0.), ('range_max', .04),
    ('ranges', []),
])
def test_invalid_reference_scan_is_discarded(field, value):
    node, received = harness()
    msg = LaserScan()
    msg.header.frame_id = 'laser'
    msg.header.stamp.sec = 99
    msg.header.stamp.nanosec = 800000000
    msg.angle_min = -3.14
    msg.angle_increment = .01
    msg.range_min = .05
    msg.range_max = 20.
    msg.ranges = [20.] * 630
    setattr(msg, field, value)
    RouteFollowerNode._on_recovery_scan(node, msg)
    assert received[-1][0] is None


@pytest.mark.parametrize('age',[.2,.6,-.1])
def test_navigator_status_uses_observation_age(age):
    from tc_route_msgs.msg import NavigationStatus
    node,received=harness()
    node.core.update_navigation_status=lambda value,**kw:received.append((value,kw))
    msg=NavigationStatus();msg.state='obstacle_stop'
    stamp=100.-age;msg.header.stamp.sec=int(stamp)
    msg.header.stamp.nanosec=round((stamp-int(stamp))*1e9)
    RouteFollowerNode._on_navigation_status(node,msg)
    value,kw=received[-1]
    if 0<=age<=.5:
        assert value=='obstacle_stop' and kw['observed_age']==pytest.approx(age)
    else:assert value is None
