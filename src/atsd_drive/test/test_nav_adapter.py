"""Exercise production ROS callbacks with only transport/message types stubbed."""
import importlib.util
from pathlib import Path
import sys
import types
from unittest.mock import Mock

import numpy as np
import pytest

from atsd_drive.local_planner import Decision, LocalPlanner, ScanSpace
from atsd_drive.road_logic import RoadNav, Roads

NS = types.SimpleNamespace


@pytest.fixture
def adapter(monkeypatch):
    class Message:
        def __init__(self, **kw): self.__dict__.update(kw)
    class FakeNode:
        def __init__(self, name): self.params={}; self.subscriptions=[]
        def declare_parameter(self, name, value): self.params[name]=value
        def get_parameter(self, name): return NS(value=self.params[name])
        def get_logger(self): return Mock()
        def create_publisher(self, *args): return Mock()
        def create_subscription(self, kind, topic, callback, *args): self.subscriptions.append(topic)
        def create_timer(self, *args): pass
    modules={
        'rclpy': {},'rclpy.node':{'Node':FakeNode},'rclpy.qos':{'qos_profile_sensor_data':object()},
        'geometry_msgs.msg':{n:Message for n in ('PoseStamped','PoseWithCovarianceStamped','TransformStamped','Twist','TwistStamped','TwistWithCovarianceStamped')},
        'nav_msgs.msg':{n:Message for n in ('Odometry','Path')},
        'sensor_msgs.msg':{n:Message for n in ('Imu','LaserScan','NavSatFix','NavSatStatus')},
        'std_msgs.msg':{n:Message for n in ('Float32','String')},'tf2_ros':{'TransformBroadcaster':lambda _:Mock()}}
    for name,attrs in modules.items():
        mod=types.ModuleType(name);mod.__dict__.update(attrs);monkeypatch.setitem(sys.modules,name,mod)
    spec=importlib.util.spec_from_file_location('tested_nav',Path(__file__).resolve().parents[1]/'atsd_drive/nav_node.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    clock=[10.]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    node=module.NavNode.__new__(module.NavNode)
    node.nav=RoadNav(Roads(allow_direct=True));node.nav.filter.set_manual(0.,0.,0.);node.nav.plan((5.,0.))
    node.local=LocalPlanner();node.avoidance=Decision();node.blocked_since=None;node.blocked_timeout=30.
    node.odom=(0.,0.,0.);node.odom_t=10.;node.v_odom=node.w_odom=0.
    node.space=None;node.scan_pose=None;node.scan_t=0.
    node.laser=(.29,0.,0.);node.laser_frame='laser_frame'
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(clock[0]*1e9)))
    node.leg=('TO_DROP','goal');node.leg_t=0.;node.result=None
    node.lane_t=0.;node.lane_timeout=.5;node.lane=None
    node.last_plan_pub=10.;node.no_pos_timeout=20.
    node.publish_tf=Mock();node.publish_command=Mock();node.pub_remain=Mock();node.publish_plan=Mock()
    node.publish_result=Mock();node.event=Mock();node.get_logger=Mock(return_value=Mock())
    return module,node,clock


def scan(stamp=9.9,frame='laser_frame'):
    sec=int(stamp)
    return NS(header=NS(stamp=NS(sec=sec,nanosec=int((stamp-sec)*1e9)),frame_id=frame),
              ranges=np.full(455,np.inf),angle_min=-np.pi,angle_increment=2*np.pi/455,range_min=.05,range_max=12.)


def test_scan_rejects_delayed_wrong_frame_and_missing_odom(adapter):
    _,node,_=adapter
    node.on_scan(scan(9.));assert node.space is None
    node.on_scan(scan(frame='wrong'));assert node.space is None
    node.odom=None;node.on_scan(scan());assert node.space is None
    node.odom=(0.,0.,0.);node.on_scan(scan())
    assert isinstance(node.space,ScanSpace) and node.scan_pose==(0.,0.,0.)
    assert abs(node.scan_t-9.9)<1e-6


def test_tick_requires_lidar_and_stops_after_scan_loss(adapter):
    _,node,clock=adapter
    node.tick();node.publish_command.assert_called_with(0.,0.)
    node.on_scan(scan());node.tick()
    assert node.publish_command.call_args.args[0]>0
    clock[0]=10.+node.local.cfg.scan_timeout+.01;node.odom_t=clock[0];node.tick()
    node.publish_command.assert_called_with(0.,0.)
    assert node.avoidance.state=='stale_scan'


@pytest.mark.parametrize('command', [Decision(.25,0.,'avoid'), Decision(0.,-.5,'pivot')])
def test_expired_during_search_is_not_published_as_fresh_motion(adapter,command):
    _,node,clock=adapter
    node.on_scan(scan())
    def slow_search(*a,**kw):
        clock[0]=10.+max(node.local.cfg.scan_timeout,node.local.cfg.odom_timeout)+.01
        return command
    node.local.decide=slow_search
    node.tick()
    node.publish_command.assert_called_with(0.,0.)
    assert node.avoidance.state=='stale_after_planning'


def test_blocked_timeout_fails_and_mission_pause_stops(adapter):
    module,node,clock=adapter
    node.tick();clock[0]=41.;node.tick()
    assert node.result==(('TO_DROP','goal'),False) and node.leg is None
    node.publish_command.assert_called_with()
    node.leg=('TO_DROP','goal');node.result=None
    node.local.reverse_distance=2.
    node.on_state(module.String(data='{"state":"TO_DROP","to":"goal","pause":["red_light"]}'))
    assert node.leg is None and not node.nav.active and node.local.reverse_distance==0.


def test_graph_replacement_invalidates_active_path(adapter):
    _,node,_=adapter
    node.local.reverse_distance=2.
    node.invalidate_road_plan()
    assert not node.nav.active
    assert node.local.reverse_distance==0.
    node.publish_command.assert_called_with()
    node.publish_plan.assert_called_once()


def test_delivery_point_coordinates_take_priority_over_same_named_road_node(adapter,tmp_path):
    import json
    _,node,_=adapter
    node.points_file=str(tmp_path/'points.json')
    (tmp_path/'points.json').write_text(json.dumps([{'id':'kpp','x':10,'y':2}]))
    node.nav.roads=Roads({'kpp':[0,0],'home':[5,0]},[['kpp','home']])
    assert node.goal_of('kpp')==(10.,2.)
    assert node.goal_of('home')==(5.,0.)


def test_production_graph_without_roads_fails_instead_of_driving_direct(adapter):
    _,node,_=adapter
    node.nav.roads=Roads()
    node.nav.stop()
    node.load_roads=Mock()
    node.goal_of=Mock(return_value=(5.,0.))
    node.try_plan()
    assert node.result==(('TO_DROP','goal'),False)
    assert not node.nav.active
    node.publish_command.assert_called_with()


def test_recovery_off_road_still_proposes_route_command(adapter):
    _, node, _ = adapter
    node.on_scan(scan())
    node.local.mode = 'avoid'
    node.nav.filter.X[1] = 1.
    node.local.decide = Mock(return_value=Decision(.25,0.,'following'))
    node.tick()
    assert node.local.decide.call_args.kwargs['preferred'] is not None


def test_single_false_lane_cannot_steer_straight_route(adapter):
    _, node, clock = adapter
    node.on_scan(scan())
    node.lane_t = clock[0]
    node.lane = {'lines':1, 'offset':-1.7, 'angle':.1}
    node.local.decide = Mock(return_value=Decision(.25,0.,'following'))
    node.tick()
    assert node.local.decide.call_args.kwargs['preferred'][1] == 0.


def test_reverse_preference_uses_final_distance_not_lookahead(adapter):
    _, node, _ = adapter
    node.nav.plan((20.,0.))
    node.on_scan(scan())
    node.local.decide = Mock(return_value=Decision(.25,0.,'following'))
    node.tick()
    assert not node.local.decide.call_args.kwargs['short_reverse_allowed']


def test_explicit_lane_loss_clears_previous_observation(adapter):
    _,node,_=adapter
    node.on_lane(NS(data='0.1 0.05 3.5 2'))
    assert node.lane is not None
    node.on_lane(NS(data='none'))
    assert node.lane is None and node.lane_t == 0.


def test_local_mode_starts_without_satellite_subscriptions_and_uses_manual_pose(adapter):
    module, _, _ = adapter
    node = module.NavNode()
    assert not node.nav.filter.ready
    assert {'initialpose','drive/odom','imu/data','scan'} <= set(node.subscriptions)
    assert not any(t.startswith(('gnss/', 'wifi/')) for t in node.subscriptions)
    node.publish_command = Mock()
    node.publish_status = Mock()
    q = NS(x=0., y=0., z=0., w=1.)
    node.on_initialpose(NS(pose=NS(pose=NS(position=NS(x=12.,y=-4.),orientation=q))))
    assert node.nav.filter.ready and node.nav.filter.manual
    for x in (0., 1.):
        node.on_odom(NS(pose=NS(pose=NS(position=NS(x=x,y=0.),orientation=q)),
                        twist=NS(twist=NS(linear=NS(x=.5),angular=NS(z=0.)))))
    assert np.allclose(node.nav.filter.X[:2], [13.,-4.])


def test_pivot_is_checked_motion_and_stops_on_scan_loss(adapter):
    _, node, clock = adapter
    node.nav.plan((0., -6.))
    node.blocked_since = -25.
    node.on_scan(scan())
    node.tick()
    assert node.blocked_since is None and node.avoidance.state == 'pivot'
    node.publish_command.assert_called_with(0., -.25)
    clock[0] += 1.
    node.odom_t = clock[0]
    node.tick()
    node.publish_command.assert_called_with(0., 0.)
    assert node.avoidance.state == 'stale_scan'


def test_status_distinguishes_requested_pivot_from_encoder_rate(adapter):
    import json
    _, node, clock = adapter
    node.load_roads = Mock()
    node.imu_yaw = None
    node.pub_status = Mock()
    node.nav.plan((0., -6.))
    node.on_scan(scan())
    node.tick()
    node.w_odom = -.12
    node.publish_status()
    status = json.loads(node.pub_status.publish.call_args.args[0].data)
    assert (status['avoidance'], status['command_w'], status['odom_w']) == ('pivot', -.25, -.12)
    clock[0] += 1.
    node.tick()
    node.publish_status()
    status = json.loads(node.pub_status.publish.call_args.args[0].data)
    assert status['command_w'] == 0. and status['odom_w'] is None
