"""Safety and geometry tests of the production planner; no ROS dependencies."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

from atsd_drive.local_planner import LocalCfg, LocalPlanner, ScanSpace, advance, relative_pose
from atsd_drive.road_logic import RoadNav, Roads
from atsd_drive.protocol import nav_command_fresh

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools'))
from simulate_avoidance import collision, raycast, rectangle, run, scenarios


def space(segments=(), cfg=None, ranges=None):
    cfg = cfg or LocalCfg()
    if ranges is None:
        ranges = raycast((0., 0., 0.), segments)
    return ScanSpace(ranges, -math.pi, 2*math.pi/455, .05, 12., cfg)


def command(planner, scan, **kw):
    args = dict(pose=(0.,0.,0.), goal=(4.,0.), now=10., scan_age=.1)
    args.update(kw)
    return planner.decide(scan, **args)


def test_positive_inf_is_free_nan_and_negative_inf_unknown():
    c=LocalCfg()
    for value, clear in ((np.inf,True),(np.nan,False),(-np.inf,False),(0.,False)):
        s=space(cfg=c,ranges=np.full(455,value))
        assert (s.arc((0,0,0),1.,0.) is not None) == clear
    # +inf authorizes only the sensor range, not infinite travel.
    s=ScanSpace(np.full(455,np.inf),-math.pi,2*math.pi/455,.05,1.,c)
    assert s.arc((0,0,0),2.,0.) is None


def test_occluded_space_behind_wall_is_not_free():
    s=space(rectangle(2.,-1.,2.1,1.))
    assert s.clear([(0.,0.,0.)])
    assert not s.clear([(3.,0.,0.)])


def test_partial_front_scan_never_authorizes_reverse():
    c=LocalCfg()
    s=ScanSpace(np.full(180,np.inf),-math.pi/2,math.pi/180,.05,12.,c)
    assert s.arc((0,0,0),-.4,0.) is None


@pytest.mark.parametrize('changes,state', [({'scan_age':LocalCfg().scan_timeout+.01},'stale_scan'),
    ({'scan_age':-.01},'stale_scan'),({'odom_age':LocalCfg().odom_timeout+.01},'stale_odometry'),
    ({'measured_v':float('nan')},'invalid_input')])
def test_stale_or_invalid_sensor_stops(changes,state):
    d=command(LocalPlanner(),space(),**changes)
    assert (d.v,d.w,d.state)==(0.,0.,state)


def test_new_obstacle_revokes_cached_arc_and_brakes():
    p=LocalPlanner()
    d=command(p,space(),preferred=(.25,0.))
    assert d.v>0
    blocked=space(rectangle(.8,-1.,1.,1.))
    d=command(p,blocked,now=10.1,measured_v=.25)
    assert d.v<=0  # no continuing forward on an old trajectory
    # Already inside the stopping envelope: only a stop command is allowed.
    d=command(p,space(rectangle(.55,-1.,.6,1.)),now=10.2,measured_v=.25)
    assert (d.v,d.w,d.state)==(0.,0.,'braking_blocked')


def test_reverse_requires_free_rear_and_obeys_disable_switch():
    walls=rectangle(.9,-1.,1.,1.)
    cfg=LocalCfg(budget_s=2.,max_nodes=80)
    d=command(LocalPlanner(cfg),space(walls,cfg))
    assert d.v<0
    cfg.allow_reverse=False
    d=command(LocalPlanner(cfg),space(walls,cfg))
    assert d.v==d.w==0
    cfg.allow_reverse=True
    d=command(LocalPlanner(cfg),space(walls+rectangle(-.9,-1.,-.8,1.),cfg))
    assert d.v==d.w==0


def test_gear_change_waits_for_actual_stop():
    p=LocalPlanner(LocalCfg(budget_s=2.,max_nodes=80))
    command(p,space(),preferred=(.25,0.))
    wall=space(rectangle(.95,-1.,1.,1.))
    d=command(p,wall,now=10.1,measured_v=.10)
    assert (d.v,d.w,d.state)==(0.,0.,'gear_stop')
    d=command(p,wall,now=10.2,measured_v=0.)
    assert d.v<0


def test_stall_latches_and_never_starts_blind_reverse():
    p=LocalPlanner()
    command(p,space(),preferred=(.25,0.))
    d=command(p,space(),now=14.,preferred=(.25,0.))
    assert (d.v,d.w,d.state)==(0.,0.,'stalled')
    assert command(p,space(),now=15.).state=='stalled'
    p.reset()
    assert command(p,space(),now=16.,preferred=(.25,0.)).v>0


def test_reverse_distance_limit_at_front_wall():
    cfg=LocalCfg(budget_s=2.,max_nodes=80)
    p=LocalPlanner(cfg)
    wall=space(rectangle(.9,-1.,1.,1.))
    d=command(p,wall)
    assert d.v<0 and abs(d.w)<=abs(d.v)/cfg.radius+1e-9
    p.reverse_distance=cfg.max_reverse_m
    p.commit=None
    d=command(p,wall,now=10.1)
    assert d.v==d.w==0


def test_full_swept_body_not_just_endpoint_or_center():
    cfg=LocalCfg()
    wall=rectangle(1.,-.2,1.05,.2)
    s=space(wall,cfg)
    assert s.arc((0,0,0),2.,0.) is None
    # Independently verify one safe arc has no body collision along its sweep.
    s=space(rectangle(2.,-.4,2.5,.4),cfg)
    endpoint=s.arc((0,0,0),1.,1.,planning=True)
    assert endpoint is not None
    for dist in np.linspace(0,1,101):
        assert not collision(advance((0,0,0),dist,1.), rectangle(2.,-.4,2.5,.4),cfg)


def test_strict_arrival_does_not_finish_beside_obstacle():
    nav=RoadNav(Roads(allow_direct=True));nav.filter.set_manual(0.,0.,0.);nav.plan((4.,0.))
    nav.filter.X[:]=[4.,2.,0.]
    _,_,done=nav.tick(None,strict_arrival=True)
    assert not done and nav.active


def test_detour_disables_lane_pose_snap_and_old_lane_cache():
    nav=RoadNav(Roads(allow_direct=True));nav.filter.reset(0.,1.,0.);nav.plan((10.,0.))
    before=nav.filter.X.copy()
    nav.last_lane={'offset':-1.,'angle':0.,'width':3.,'lines':2}
    nav.tick(nav.last_lane,correct_lane=False)
    assert np.array_equal(before,nav.filter.X)
    assert nav.last_lane is None


def test_frame_transform_and_delayed_command():
    assert np.allclose(relative_pose((1.,3.,math.pi/2),(1.,2.,math.pi/2)),(1.,0.,0.))
    assert nav_command_fresh(.1,-.15,.15)
    for age in (-1.,.251,float('nan')):
        assert not nav_command_fresh(age,-.15,.15)
    assert not nav_command_fresh(.1,float('inf'),0.)


@pytest.mark.parametrize('name', ['box','left_blocked','right_blocked','slalom','dead_end'])
def test_closed_loop_escape_scenarios(name):
    # Fixed node count makes regression tests deterministic across CPU speeds.
    cfg=LocalCfg(max_nodes=100,budget_s=5.)
    result=run(name,scenarios()[name],100.,cfg)
    assert not result['collision'],result
    assert result['reached'],{k:v for k,v in result.items() if k!='trace'}
    if name=='dead_end':
        assert result['reverse_m']>.5
    for t,x,y,yaw,v,w,state in result['trace']:
        if state == 'pivot':
            # Brain may spend the first tick finishing its linear ramp.
            assert v == 0. and abs(w) <= cfg.pivot_rate
        else:
            assert abs(w)<=abs(v)/cfg.radius+1e-8


@pytest.mark.parametrize('name,expected', [('scan_loss','stale_scan'),('odom_loss','stale_odometry'),
                                         ('invalid_ranges','braking_blocked'),('moving_front','avoid')])
def test_closed_loop_sensor_failures_and_obstacle_appearance(name,expected):
    r=run(name,scenarios()[name],60.,LocalCfg(max_nodes=100,budget_s=5.))
    assert r['reached'] and not r['collision']
    assert r['states'].get(expected,0)>0


def test_attempt_timeout_is_bounded_even_while_moving():
    p=LocalPlanner();p.avoid_started=1.
    d=command(p,space(),now=122.)
    assert d.state=='escape_timeout' and d.v==d.w==0


@pytest.mark.parametrize('metadata', [(float('nan'),.1,.05,12.),(0.,0.,.05,12.),(0.,.1,.05,float('inf'))])
def test_invalid_scan_metadata_cannot_authorize_motion(metadata):
    s=ScanSpace(np.full(455,np.inf),*metadata,LocalCfg())
    assert not s.clear([(0.,0.,0.)])


def test_first_reverse_command_waits_for_existing_forward_motion():
    p=LocalPlanner(LocalCfg(max_nodes=80,budget_s=5.))
    d=command(p,space(rectangle(.95,-1.,1.,1.)),measured_v=.1)
    assert d.state=='gear_stop' and d.v==d.w==0.


@pytest.mark.parametrize('spacing', [.8, .9, 1.0])
def test_real_packet_raster_in_empty_space_never_interrupts_motion(spacing):
    from atsd_sensors.lidar_logic import bins_from_packets

    for phase in np.linspace(0, 12*spacing, 60, endpoint=False):
        starts = np.arange(phase, phase+360, 12*spacing) % 360
        ranges, _, _ = bins_from_packets(
            starts, (starts+11*spacing) % 360, [bytes(36)]*len(starts), 455)
        decision = command(LocalPlanner(), space(ranges=ranges), preferred=(.25, 0.))
        assert decision.state == 'following', (spacing, phase, decision)
        assert decision.v == .25


@pytest.mark.parametrize('preferred', [(.25, .5), (0., .5)])
def test_nearby_rear_goal_preferred_over_clear_forward_turn(preferred):
    cfg = LocalCfg(radius=.5)
    d = command(LocalPlanner(cfg), space(cfg=cfg), goal=(-1., .2), preferred=preferred)
    assert d.v == -.15 and d.w < 0 and abs(d.w/d.v) <= 2.


def test_short_reverse_waits_for_stop_and_respects_rear_obstacle():
    cfg = LocalCfg(radius=.5)
    p = LocalPlanner(cfg)
    d = command(p, space(cfg=cfg), goal=(-1., 0.), preferred=(.25,.5), measured_v=.1)
    assert d.state == 'gear_stop' and d.v == 0
    # Backing arc must not be authorized through a wall behind the body.
    d = command(LocalPlanner(cfg), space(rectangle(-.85,-2.,-.75,2.),cfg),
                goal=(-1.,0.), preferred=(.25,.5))
    assert d.v >= 0
    cfg.allow_reverse = False
    d = command(LocalPlanner(cfg), space(cfg=cfg), goal=(-1.,0.), preferred=(.25,.5))
    assert d.v >= 0


def test_clear_route_uses_cruise_speed_but_requires_full_proposed_stop():
    cfg = LocalCfg(cruise_speed=.8)
    d = command(LocalPlanner(cfg), space(cfg=cfg), preferred=(.8,0.))
    assert d.state == 'following' and d.v == .8
    # At rest, current braking distance is zero. A short free horizon still
    # must not authorize acceleration to .8 m/s in front of a wall.
    d = command(LocalPlanner(cfg), space(rectangle(2.,-3.,2.1,3.),cfg), preferred=(.8,0.))
    assert d.v <= cfg.forward_speed


def test_clear_route_can_end_avoidance_before_timeout_fault():
    p = LocalPlanner()
    p.mode = 'avoid'; p.avoid_started = 1.
    d = command(p, space(), now=200., preferred=(.8,0.))
    assert d.state == 'following' and p.avoid_started is None


def test_near_lookahead_does_not_force_reverse_on_distant_route():
    p = LocalPlanner(LocalCfg(radius=.5))
    d = command(p, space(cfg=p.cfg), goal=(-.1,4.), preferred=(.25,.5),
                short_reverse_allowed=False)
    assert d.state == 'following' and d.v > 0


def test_clear_arc_orbiting_goal_is_not_accepted_as_route_recovery():
    p = LocalPlanner()
    d = command(p, space(), goal=(0.,1.), preferred=(.25,.25))
    assert d.state != 'following'


def test_short_reverse_does_not_bypass_expired_attempt():
    p = LocalPlanner()
    p.avoid_started = 1.
    d = command(p, space(), now=200., goal=(-1.,0.))
    assert d.state == 'escape_timeout' and d.v == 0.


def test_half_meter_corridor_keeps_side_walls_out_of_planned_footprint():
    c=LocalCfg(front=.64,rear=.26,half_width=.20)
    walls=[((-2.,-.4),(5.,-.4)),((-2.,.4),(5.,.4))]
    s=space(walls,c)
    for footprint in (s.foot,s.plan_foot,s.plan_foot_forward):
        assert np.max(np.abs(footprint[:,1])) == pytest.approx(.25)
    assert s.arc((0,0,0),1.,0.,planning=True) is not None
    assert s.arc((0,0,0),1.,1.,planning=True) is None


def test_rejoin_straight_corridor_unwinds_steering_before_hitting_wall():
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5)
    walls = [((-2., -.8), (7., -.8)), ((-2., .8), (7., .8))]
    scan = space(walls, cfg)
    pose = (0., 0., .15)
    # The immediate correction is safe, but holding it for 4m turns into a wall.
    assert scan.arc(pose, 1.2, -.2, planning=True) is not None
    assert scan.arc(pose, 4., -.2, planning=True) is None
    planner = LocalPlanner(cfg)
    planner.mode = 'avoid'
    planner.avoid_started = 1.
    result = command(planner, scan, pose=pose, preferred=(.25, -.05))
    assert result.state == 'following'
    assert result.w < 0 and result.v > 0
    assert planner.avoid_started is None


def test_rejoin_preview_does_not_accept_wall_beyond_immediate_correction():
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5)
    scan = space(rectangle(3., -2., 3.1, 2.), cfg)
    planner = LocalPlanner(cfg)
    planner.mode = 'avoid'
    planner.avoid_started = 1.
    result = command(planner, scan, pose=(0., 0., .15), preferred=(.25, -.05))
    assert result.state != 'following'
    assert planner.avoid_started == 1.


@pytest.mark.parametrize('rate', [.5, -.5])
def test_pivot_requires_stop_and_allows_continued_rotation_only_in_same_direction(rate):
    p = LocalPlanner()
    scan = space()
    request = dict(preferred=(0., rate), goal=(0., 4.))
    assert command(p, scan, measured_v=.1, **request).state == 'gear_stop'
    for w in (0., rate):
        d = command(p, scan, measured_w=w, **request)
        assert (d.v, d.w, d.state) == (0., rate, 'pivot')
    assert command(p, scan, measured_w=-rate, **request).state == 'gear_stop'
    assert command(p, scan, measured_w=rate, preferred=(.5, 0.)).state == 'gear_stop'


@pytest.mark.parametrize('obstacle', [
    (-.1, .6, .1, .7), (-.1, -.7, .1, -.6), (-.7, -.1, -.6, .1),
    (1., -.1, 1.1, .1),  # outside rotation disk, inside VEX front guard
])
def test_pivot_checks_offset_body_and_rechecks_when_obstacle_appears(obstacle):
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5)
    p = LocalPlanner(cfg)
    request = dict(preferred=(0., .5), goal=(0., 4.))
    assert command(p, space(cfg=cfg), **request).state == 'pivot'
    scan = space(rectangle(*obstacle), cfg)
    assert scan.clear([(0., 0., 0.)])
    d = command(p, scan, now=10.1, measured_w=.5, **request)
    assert not d.moving and d.state in ('pivot_blocked', 'braking_blocked')
    assert not command(p, scan, now=10.2, **request).moving


def test_pivot_requires_full_scan_including_individual_rays_and_sensor_range():
    cfg = LocalCfg()
    ranges = np.full(455, np.inf)
    for value in (np.nan, -np.inf, .3):
        ranges[121] = value
        assert not space(ranges=ranges).pivot_clear((0., 0., 0.))
    for n, limit in ((454, 12.), (455, .8)):
        scan = ScanSpace(np.full(n, np.inf), -math.pi, 2*math.pi/455, .05, limit, cfg)
        assert not scan.pivot_clear((0., 0., 0.))


def test_pivot_stall_and_progress_with_fresh_scans():
    p = LocalPlanner()
    request = dict(preferred=(0., .5), goal=(0., 4.))
    for now in range(10, 16):
        d = command(p, space(), now=now, world_pose=(0., 0., now*.5), **request)
        assert d.state == 'pivot'
    d = command(p, space(), now=19., world_pose=(0., 0., 7.5), **request)
    assert not d.moving and d.state == 'stalled'


@pytest.mark.parametrize('name', ['pivot_left', 'pivot_right', 'pivot_180', 'pivot_scan_loss'])
def test_closed_loop_pivot_with_installed_dimensions(name):
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5)
    result = run(name, scenarios()[name], 40., cfg)
    assert result['reached'] and not result['collision'] and result['reverse_m'] == 0.
    turns = [t for t in result['trace'] if t[-1] == 'pivot']
    assert turns and all(x == y == v == 0. and 0. < abs(w) <= .5 for _, x, y, _, v, w, _ in turns)
    if name == 'pivot_scan_loss':
        assert any(t[-1] == 'stale_scan' and t[4] == t[5] == 0. for t in result['trace'])


def test_detour_facing_backwards_uses_checked_pivot_instead_of_short_reverse():
    p = LocalPlanner(LocalCfg(radius=.5, pivot_rate=.4))
    p.mode = 'avoid'
    p.history = [(0., 0.)]
    p.reverse_distance = 1.
    d = command(p, space(cfg=p.cfg), goal=(-3., .1), preferred=(.25, .5))
    assert d.state == 'pivot' and d.v == 0. and d.w == .4
    assert p.reverse_distance == 1.
    # A new return outside the stationary footprint still blocks the rotation.
    blocked = space(rectangle(-.1, .48, .1, .55), p.cfg)
    d = command(p, blocked, goal=(-3., .1), measured_w=.4, now=10.1, preferred=(.25, .5))
    assert not d.moving and d.state == 'braking_blocked'


def test_detour_pivot_rechecks_exit_before_continuing_and_obeys_timeout():
    p = LocalPlanner()
    scan = space(rectangle(1.7, -.5, 2., .5))
    d = command(p, scan, preferred=(.8, 0.))
    assert d.state == 'pivot'
    angle = p.pivot_yaw
    x, y = 1.4*math.cos(angle), 1.4*math.sin(angle)
    blocked = space(rectangle(x-.1, y-.1, x+.1, y+.1))
    assert blocked.pivot_clear((0., 0., 0.))
    d = command(p, blocked, now=10.1, measured_w=d.w, preferred=(.8, 0.))
    assert d.state == 'pivot_blocked' and not d.moving and p.pivot_yaw is None
    assert command(p, scan, now=10.2, preferred=(.8, 0.)).state == 'pivot'
    d = command(p, scan, now=131., world_pose=(0., 0., .3), preferred=(.8, 0.))
    assert not d.moving and d.state == 'escape_timeout'


def test_brake_before_changing_from_cruise_to_tight_avoidance_curve():
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5)
    scan = space(rectangle(2.2, -.4, 2.5, .4), cfg)
    d = command(LocalPlanner(cfg), scan, measured_v=.5, preferred=(.8, 0.))
    assert not d.moving and d.state == 'gear_stop'


@pytest.mark.parametrize('name', ['rejoin_obstacle', 'rejoin_accel', 'rejoin_late'])
def test_obstacle_appears_while_rejoining(name):
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5, max_nodes=22, budget_s=5.)
    r = run(name, scenarios()[name], cfg=cfg)
    assert r['reached'] and not r['collision']
    added = next(i for i, walls in enumerate(r['snapshots']) if len(walls) > len(r['geometry']))
    assert r['trace'][added-1][-1] == 'following'
    after = r['trace'][added:]
    assert any(t[-1] == 'avoid' for t in after)
    assert max(abs(t[3]) for t in after) < math.radians(160)
    if name == 'rejoin_late':
        assert any(t[-1] == 'pivot' and t[4] == 0. and t[5] != 0. for t in after)


def test_one_clear_scan_during_braking_cannot_restart_drive():
    p = LocalPlanner()
    obstacle = space(rectangle(.55, -1., .6, 1.))
    assert command(p, obstacle, measured_v=.25).state == 'braking_blocked'
    d = command(p, space(), now=10.1, measured_v=.18, preferred=(.8, 0.))
    assert not d.moving and d.state == 'braking_blocked'
    d = command(p, space(), now=10.6, measured_v=0., preferred=(.8, 0.))
    assert d.state == 'following' and d.v > 0.


def test_obstacle_crossing_front_guard_mid_turn_vetoes_detour_direction():
    cfg = LocalCfg(front=.64, rear=.26, half_width=.2, radius=.5)
    scan = space(rectangle(.70, .70, .78, .78), cfg)
    pose = (0., 0., 0.)
    assert scan.pivot_clear(pose)
    assert scan.front_clear(pose) and scan.front_clear((0., 0., math.pi/2))
    assert not scan.turn_front_clear(pose, math.pi/2)
    assert scan.turn_front_clear(pose, -math.pi/2)


@pytest.mark.parametrize('name,side', [('plant_left', -1), ('plant_right', 1)])
def test_choose_free_corridor_before_passing_plant(name, side):
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5, max_nodes=22, budget_s=5.)
    case = scenarios()[name]
    scan = space(case[0], cfg)
    # The immediate exits both fit. A fixed tie-breaker will fail one mirror.
    for sign in (-1, 1):
        angle = sign*math.radians(30)
        assert scan.arc((0., 0., angle), 1.2, 0., planning=True, detour=True)
    r = run(name, case, cfg=cfg)
    assert r['reached'] and not r['collision']
    assert r['trace'][0][5]*side > 0
    passing = [t[2] for t in r['trace'] if 2. <= t[1] <= 2.8]
    assert passing and all(y*side > .55+cfg.half_width for y in passing)


@pytest.mark.parametrize('side', [-1, 1])
def test_forward_arc_also_prefers_open_side_when_pivot_unavailable(side):
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5, max_nodes=22, budget_s=5.)
    y = -side*1.25
    walls = (rectangle(1.7, -.55, 2.5, .55) + rectangle(2.4, y-.2, 2.8, y+.2)
             + rectangle(-.8, -.25, -.72, .25))
    scan = space(walls, cfg)
    assert not scan.pivot_clear((0., 0., 0.))
    d = command(LocalPlanner(cfg), scan, preferred=(.8, 0.))
    assert d.state == 'avoid' and d.v > 0 and d.w*side > 0


def test_initial_turn_with_visible_plant_at_different_ranges_and_start_angles():
    from itertools import product
    cfg = LocalCfg(front=.64, rear=.26, half_width=.20, radius=.5)
    box = rectangle(2., -.55, 2.8, .55)
    for x, offset, width, yaw, side in product((2.3, 2.6, 3.25, 3.6), (1.15, 1.4, 1.65),
                                               (.25, .4), (-5, 0, 5), (-1, 1)):
        start = (0., 0., math.radians(yaw))
        y, h = side*offset, width/2
        ranges = raycast(start, box+rectangle(x-h, y-h, x+h, y+h))
        assert np.any(ranges < raycast(start, box))
        goal = relative_pose((4.5, 0., 0.), start)[:2]
        d = command(LocalPlanner(cfg), space(cfg=cfg, ranges=ranges), goal=goal, preferred=(.8, 0.))
        assert d.state == 'pivot' and d.w*side < 0, (x, y, width, yaw, d)
