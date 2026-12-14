"""Checked pivots and bounded local arc search in observed lidar free space; no GPS or ROS dependency.
Positive infinity means free to range_max; NaN and missing sectors remain unknown. This is local
avoidance, not global road replanning or a guarantee against unobserved hazards.
"""
from dataclasses import dataclass
import heapq
import math
import time

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def relative_pose(pose, anchor):
    dx, dy = pose[0]-anchor[0], pose[1]-anchor[1]
    c, s = math.cos(anchor[2]), math.sin(anchor[2])
    return (c*dx+s*dy, -s*dx+c*dy, wrap(pose[2]-anchor[2]))


@dataclass
class LocalCfg:
    front: float = .35
    rear: float = .40
    half_width: float = .25
    lateral_margin: float = .05
    margin: float = .12
    resolution: float = .05
    extent: float = 7.0
    radius: float = 1.0
    cruise_speed: float = .8
    forward_speed: float = .25
    reverse_speed: float = .15
    pivot_rate: float = .5
    allow_reverse: bool = True  # user verified unobstructed 360-degree lidar coverage
    scan_timeout: float = .70
    odom_timeout: float = .50
    deceleration: float = .35  # conservative; measure under load
    latency: float = .65  # DDS command age + Brain watchdog + control-cycle allowance
    step: float = .40
    max_nodes: int = 700
    budget_s: float = .04
    short_reverse_m: float = 5.0  # prefer backing to a nearby goal behind the robot
    max_reverse_m: float = 5.0
    stall_s: float = 3.0
    max_avoid_s: float = 120.0

    def __post_init__(self):
        positive = (self.front, self.rear, self.half_width, self.lateral_margin, self.margin, self.resolution,
                    self.extent, self.radius, self.cruise_speed, self.forward_speed, self.reverse_speed,
                    self.pivot_rate, self.deceleration, self.step, self.scan_timeout, self.odom_timeout,
                    self.budget_s, self.short_reverse_m, self.max_reverse_m, self.stall_s, self.max_avoid_s)
        if not all(math.isfinite(x) and x > 0 for x in positive):
            raise ValueError('Local planner dimensions, speeds and limits must be positive and finite')
        if self.radius <= self.half_width or not math.isfinite(self.latency) or self.latency < 0 or self.max_nodes < 1:
            raise ValueError('Invalid turn radius, latency or search limit')


def advance(pose, distance, curvature):
    x, y, yaw = pose
    turn = distance * curvature
    if abs(curvature) < 1e-8:
        return (x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw)
    return (x + (math.sin(yaw + turn) - math.sin(yaw)) / curvature,
            y + (math.cos(yaw) - math.cos(yaw + turn)) / curvature, wrap(yaw + turn))


class ScanSpace:
    """Observed free cells in the robot frame at scan receipt, including occlusion.
    A finite first return proves free space only before that return. Positive
    infinity proves free space to range_max; NaN/missing rays remain unknown. The current body interior is the sole exception.
    """
    def __init__(self, ranges, angle_min, angle_increment, range_min, range_max,
                 cfg, laser=(.29, 0., 0.)):
        self.cfg = cfg
        self.n = int(math.ceil(2 * cfg.extent / cfg.resolution)) + 1
        axis = (np.arange(self.n) - self.n // 2) * cfg.resolution
        x, y = np.meshgrid(axis, axis)
        lx, ly, lyaw = laser
        dx, dy = x - lx, y - ly
        angles = np.arctan2(dy, dx) - lyaw
        values = np.asarray(ranges, dtype=float)
        self.pivot_returns = None
        self.free = np.zeros((self.n, self.n), dtype=bool)
        if (values.ndim != 1 or len(values) < 3 or
                not all(math.isfinite(z) for z in (angle_min, angle_increment, range_min, range_max, *laser)) or
                angle_increment <= 0 or range_min < 0 or range_max <= range_min):
            return
        # Use periodic indexing only for a genuinely full revolution.
        full = len(values) * angle_increment >= 2 * math.pi - 1.5 * angle_increment
        # Keep individual rays for rotation. A single narrow obstacle or missing
        # ray may lie between raster cell centres.
        if (abs(len(values)*angle_increment - 2*math.pi) < .5*angle_increment and
                np.all(np.isposinf(values) | ((values >= range_min) & (values <= range_max)))):
            a = angle_min + lyaw + np.arange(len(values))*angle_increment
            r = np.minimum(values, range_max)
            self.pivot_returns = (lx, ly, lx + r*np.cos(a), ly + r*np.sin(a))
        relative = (angles - angle_min) % (2 * math.pi)
        index = np.rint(relative / angle_increment).astype(int)
        valid_index = np.ones_like(index, bool) if full else index < len(values)
        index = index % len(values) if full else np.clip(index, 0, len(values)-1)
        measured = values[index]
        distance = np.hypot(dx, dy)
        finite = (np.isfinite(measured) & (measured >= range_min) & (measured <= range_max)) | np.isposinf(measured)
        measured = np.where(np.isposinf(measured), range_max, measured)
        self.free = valid_index & finite & (distance < measured - cfg.resolution) & (distance >= range_min)
        self.free |= (x <= cfg.front) & (x >= -cfg.rear) & (abs(y) <= cfg.half_width)
        # Dense footprint includes interior, not just centre or leading edge.
        fx = np.linspace(-cfg.rear-cfg.margin, cfg.front+cfg.margin,
                         int(math.ceil((cfg.front+cfg.rear+2*cfg.margin)/(cfg.resolution/2)))+1)
        fy = np.linspace(-cfg.half_width-cfg.lateral_margin, cfg.half_width+cfg.lateral_margin,
                         int(math.ceil((2*cfg.half_width+2*cfg.lateral_margin)/(cfg.resolution/2)))+1)
        self.foot = np.array(np.meshgrid(fx, fy)).reshape(2, -1).T
        # Extra raster/scan-to-scan clearance for planned movement; the stopping
        # check uses the configured physical margin. Forward guard mirrors Brain.
        extra = .15
        fy = np.arange(-cfg.half_width-cfg.lateral_margin, cfg.half_width+cfg.lateral_margin+.025, .05)
        fx = np.arange(-cfg.rear-cfg.margin-extra, cfg.front+cfg.margin+extra+.025, .05)
        self.plan_foot = np.array(np.meshgrid(fx, fy)).reshape(2, -1).T
        gx = np.arange(cfg.front, cfg.front+.60, .05)
        gy = np.linspace(-cfg.half_width-cfg.lateral_margin, cfg.half_width+cfg.lateral_margin,
                         int(math.ceil(2*(cfg.half_width+cfg.lateral_margin)/.05))+1)
        self.front_guard = np.array(np.meshgrid(np.arange(cfg.front, cfg.front+.55, .1), gy)).reshape(2, -1).T
        # Leave one extra cell at either side of detour endpoints to tolerate
        # scan-to-scan shifts of a grazing corner. Braking margins stay intact.
        side = cfg.half_width+cfg.lateral_margin+cfg.resolution
        self.detour_sides = np.array(np.meshgrid(fx, [-side, side])).reshape(2, -1).T
        self.plan_foot_forward = np.concatenate((self.plan_foot, np.array(np.meshgrid(gx,gy)).reshape(2,-1).T))

    def clear(self, poses, planning=False, forward=False):
        if not hasattr(self, 'foot'):
            return False
        foot = self.foot
        if planning:
            foot = self.plan_foot_forward if forward else self.plan_foot
        return self._clear_points(poses, foot)

    def _clear_points(self, poses, foot):
        poses = np.asarray(poses).reshape(-1, 3)
        cs, sn = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
        x = poses[:, 0:1] + cs * foot[:, 0] - sn * foot[:, 1]
        y = poses[:, 1:2] + sn * foot[:, 0] + cs * foot[:, 1]
        ix = np.rint(x / self.cfg.resolution).astype(int) + self.n // 2
        iy = np.rint(y / self.cfg.resolution).astype(int) + self.n // 2
        if np.any((ix < 0) | (iy < 0) | (ix >= self.n) | (iy >= self.n)):
            return False
        return bool(self.free[iy, ix].all())

    def corridor_advantage(self, pose, goal):
        """Extra visible depth on the left vs right of the route, in metres.

        Compare parallel strips of robot width beside the blocked path. The
        first unknown or occupied cell ends each strip. This ranks exits only,
        never authorizes a turn or an arc through unobserved space.
        """
        c = self.cfg
        dx, dy = goal[0]-pose[0], goal[1]-pose[1]
        distance = math.hypot(dx, dy)
        if distance < 1.2:
            return 0.
        cs, sn = dx/distance, dy/distance
        step = c.resolution
        half = math.ceil((c.half_width+c.lateral_margin+step)/step)
        along = np.arange(.8, min(4.5, distance), step)
        # Sample centres from one vehicle width out to 1.8 m either side.
        across = np.arange(half, max(2*half, round(1.8/step))+half+1)*step
        side = np.array([1., -1.])[:, None, None]*across[None, :, None]
        ix = np.rint((pose[0]+cs*along-sn*side)/step).astype(int) + self.n//2
        iy = np.rint((pose[1]+sn*along+cs*side)/step).astype(int) + self.n//2
        valid = (ix >= 0) & (iy >= 0) & (ix < self.n) & (iy < self.n)
        clear = valid & self.free[iy.clip(0, self.n-1), ix.clip(0, self.n-1)]
        depths = np.logical_and.accumulate(clear, axis=2).sum(axis=2)*step
        strips = np.lib.stride_tricks.sliding_window_view(depths, 2*half+1, axis=1)
        left, right = strips.min(axis=2).mean(axis=1)
        return float(left-right)

    def pivot_clear(self, pose, drift=0.):
        """The padded corner disk covers every angle, including braking after link loss."""
        if self.pivot_returns is None:
            return False
        c = self.cfg
        radius = math.hypot(max(c.front, c.rear)+c.margin, c.half_width+c.lateral_margin) + drift
        x, y = pose[:2]
        lx, ly, rx, ry = self.pivot_returns
        # With the laser inside the disk every ray must leave it before its
        # first return (or range_max). Check raster occlusions and blind cells too.
        if (math.hypot(x-lx, y-ly) >= radius or
                np.any(np.hypot(rx-x, ry-y) <= radius+c.resolution)):
            return False
        axis = (np.arange(self.n) - self.n // 2) * c.resolution
        if max(abs(x), abs(y)) + radius > axis[-1]:
            return False
        disk = (axis[None, :]-x)**2 + (axis[:, None]-y)**2 <= (radius+c.resolution/2)**2
        return bool(self.free[disk].all())

    def front_clear(self, pose):
        return hasattr(self, 'front_guard') and self._clear_points([pose], self.front_guard)

    def turn_front_clear(self, pose, angle):
        # The independent Brain front guard can stop a turn midway even
        # when the body disk fits. Preview it up to the proposed exit.
        n = max(1, math.ceil(abs(angle)*(self.cfg.front+.6)/(self.cfg.resolution/2)))
        poses = [(pose[0], pose[1], pose[2]+a) for a in np.linspace(0., angle, n+1)]
        return self._clear_points(poses, self.front_guard)

    def arc(self, pose, distance, curvature, planning=False, detour=False):
        # Sample rotational sweep as well as translation (corner travels farther).
        corner = math.hypot(max(self.cfg.front, self.cfg.rear)+self.cfg.margin,
                            self.cfg.half_width+self.cfg.margin)
        n = max(1, math.ceil(abs(distance)*(1+abs(curvature)*corner)/(self.cfg.resolution/2)))
        samples = [advance(pose, float(d), curvature) for d in np.linspace(0, distance, n+1)]
        if not self.clear(samples):
            return None
        if planning:
            if detour and not self._clear_points([samples[-1]], self.detour_sides):
                return None
            if not self.clear([samples[-1]], True, distance > 0):
                return None
            if distance > 0:
                # Brain vetoes forward motion when its current front corridor is blocked.
                # Check at each intermediate pose too; reversing remains available.
                if not self._clear_points(samples, self.front_guard):
                    return None
        return samples[-1]


@dataclass
class Decision:
    v: float = 0.
    w: float = 0.
    state: str = 'waiting_scan'
    nodes: int = 0
    path: tuple = ()

    @property
    def moving(self):
        return self.v != 0. or self.w != 0.


class LocalPlanner:
    def __init__(self, cfg=None):
        self.cfg = cfg or LocalCfg()
        self.reset()

    def reset(self):
        self.history = []
        self.last_pose = None
        self.reverse_distance = 0.
        self.gear = 0
        self.command = (0., 0.)
        self.motion_anchor = None
        self.motion_time = None
        self.stalled = False
        self.braking = False
        self.mode = 'waiting_scan'
        self.commit = None
        self.avoid_started = None
        self.pivot_yaw = None
        self.follow_anchor = None

    @property
    def allow_route_pivot(self):
        # During recovery the local planner chooses a checked exit heading.
        # The follower's near lane point could aim back into the obstacle.
        return self.mode != 'avoid' and not self.history

    def _key(self, p):
        return (round(p[0]/.2), round(p[1]/.2), round(wrap(p[2])/(math.pi/12)))

    def _rejoin_clear(self, space, pose, goal, horizon):
        """Preview a converging arc, not several metres at a frozen steering angle.

        This is only an escape/rejoin test. The actual requested command and
        its full braking sweep are checked separately on every control tick.
        Unknown cells and collisions still reject the entire preview.
        """
        p = tuple(pose)
        remaining = horizon
        while remaining > 1e-6:
            dx, dy = goal[0]-p[0], goal[1]-p[1]
            distance = math.hypot(dx, dy)
            if distance < .25:
                return True
            lateral = -math.sin(p[2])*dx + math.cos(p[2])*dy
            k = max(-1/self.cfg.radius, min(1/self.cfg.radius,
                                          2*lateral/(distance*distance)))
            step = min(.2, remaining, distance)
            q = space.arc(p, step, k, planning=True)
            if q is None or math.dist(q[:2], goal) >= distance:
                return False
            p = q
            remaining -= step
        return True

    def _record_visit(self, world):
        if not self.history or math.dist(world[:2], self.history[-1]) > .15:
            self.history.append(world[:2])
            self.history = self.history[-120:]

    def _pivot(self, w, measured_v, measured_w):
        self.commit = None
        self.follow_anchor = None
        if abs(measured_v) > .02 or (abs(measured_w) > .05 and measured_w*w < 0):
            self.command = (0., 0.)
            return Decision(state='gear_stop')
        self.gear = 0
        self.command = (0., w)
        return Decision(0., w, 'pivot')

    def _detour_turn(self, space, pose, goal, bearing, drift, advantage):
        """Choose a checked exit toward the distant route point, not the near lane."""
        if not space.front_clear(pose) or not space.pivot_clear(pose, drift):
            return None
        # When backing out, a clear straight strip may simply retrace the
        # blocked approach. Realign as soon as a better exit opens up.
        if (self.gear >= 0 and abs(bearing) < math.radians(55) and
                space.arc(pose, 1.2, 0., planning=True) is not None):
            return None
        # A metre of extra visible corridor can justify up to 45 degrees
        # of additional turn. Ignore small differences due to raster noise.
        def rank(offset):
            penalty = min(45., 45.*abs(advantage)) if offset*advantage < 0 else 0.
            angle = wrap(bearing+math.radians(offset))
            return (abs(offset)+penalty, abs(angle), angle)

        for offset in sorted((0, -30, 30, -45, 45, -60, 60, -75, 75), key=rank):
            angle = wrap(bearing+math.radians(offset))
            exit_pose = (pose[0], pose[1], pose[2]+angle)
            end = space.arc(exit_pose, 1.2, 0., planning=True, detour=True)
            if (end is not None and math.dist(end[:2], goal) < math.dist(pose[:2], goal)
                    and space.turn_front_clear(pose, angle)):
                return angle if abs(angle) >= math.radians(20) else None
        return None

    def decide(self, space, pose, goal, now, scan_age, measured_v=0., measured_w=0.,
               odom_age=0., world_pose=None, preferred=None, short_reverse_allowed=True):
        c = self.cfg
        world = tuple(world_pose if world_pose is not None else pose)
        if (not all(math.isfinite(x) for x in (*pose, *goal, *world, now, measured_v, measured_w, scan_age, odom_age)) or
                abs(measured_v) > 2. or abs(measured_w) > 6.):
            self.command = (0., 0.)
            return Decision(state='invalid_input')
        if space is None or scan_age < 0 or scan_age > c.scan_timeout:
            self.command = (0., 0.)
            return Decision(state='stale_scan')
        if odom_age < 0 or odom_age > c.odom_timeout:
            self.command = (0., 0.)
            return Decision(state='stale_odometry')
        if self.stalled:
            return Decision(state='stalled')
        if self.motion_anchor is None:
            self.motion_anchor, self.motion_time = world, now
        moved = math.dist(world[:2], self.motion_anchor[:2])
        if moved > .08 or abs(wrap(world[2]-self.motion_anchor[2])) > .1:
            self.motion_anchor, self.motion_time = world, now
        elif any(self.command) and now-self.motion_time > c.stall_s:
            self.stalled = True
            self.command = (0., 0.)
            return Decision(state='stalled')
        elif not any(self.command):
            self.motion_time = now
        if self.last_pose is not None and self.gear < 0:
            self.reverse_distance += math.dist(world[:2], self.last_pose[:2])
        self.last_pose = world
        # Check swept braking footprint before authorizing any new acceleration.
        stop_d = abs(measured_v) * (scan_age+c.latency) + measured_v**2/(2*c.deceleration)
        curvature = measured_w/measured_v if abs(measured_v) > .02 else 0.
        rotating = abs(measured_v) <= .02 and abs(measured_w) > .05
        # A single better scan during deceleration must not restart a curve
        # that just lost its braking clearance.
        if self.braking and (abs(measured_v) > .02 or abs(measured_w) > .05):
            self.command = (0., 0.)
            return Decision(state='braking_blocked')
        self.braking = False
        if ((rotating and not space.pivot_clear(pose, stop_d)) or
                space.arc(pose, math.copysign(stop_d, measured_v), curvature) is None):
            self.braking = True
            self.commit = None
            self.pivot_yaw = None
            self.command = (0., 0.)
            return Decision(state='braking_blocked')
        if math.dist(pose[:2], goal) < .25:
            self.command = (0., 0.)
            return Decision(state='local_goal')
        attempt_expired = self.avoid_started is not None and now-self.avoid_started > c.max_avoid_s
        reverse_ok = c.allow_reverse and c.max_reverse_m-self.reverse_distance > stop_d+.05
        dx, dy = goal[0]-pose[0], goal[1]-pose[1]
        gx = math.cos(pose[2])*dx + math.sin(pose[2])*dy
        gy = -math.sin(pose[2])*dx + math.cos(pose[2])*dy
        distance = math.hypot(gx, gy)
        if self.pivot_yaw is not None:
            angle = wrap(self.pivot_yaw-world[2])
            exit_pose = (pose[0], pose[1], pose[2]+angle)
            if attempt_expired:
                self.command = (0., 0.)
                return Decision(state='escape_timeout')
            if (not space.pivot_clear(pose, stop_d) or not space.turn_front_clear(pose, angle)
                    or space.arc(exit_pose, 1.2, 0., planning=True, detour=True) is None):
                self.pivot_yaw = None
                self.command = (0., 0.)
                return Decision(state='pivot_blocked')
            # A 5 degree undershoot shifts the exit by over 10 cm at 1.2 m.
            # Finish within one grid cell and validate the actual heading.
            if abs(angle) > math.radians(2):
                return self._pivot(math.copysign(min(c.pivot_rate, 2*abs(angle)), angle),
                                   measured_v, measured_w)
            self.pivot_yaw = None
            if space.arc(pose, 1.2, 0., planning=True, detour=True) is not None:
                # Follow the chosen opening before searching for another turn.
                self.commit = (world[:2], 1, 0., .8)
        # Prefer backing up to an initially nearby rear destination, but do
        # not mistake a heading acquired during a detour for a parking request.
        if (not attempt_expired and not self.history and short_reverse_allowed and reverse_ok
                and gx < 0 and distance <= c.short_reverse_m):
            k = 2*gy/(distance*distance)
            speed = c.reverse_speed
            reverse_stop = speed*(scan_age+c.latency) + speed**2/(2*c.deceleration)
            sweep = max(c.step, reverse_stop)
            if (abs(k) <= 1/c.radius and
                    sweep <= c.max_reverse_m-self.reverse_distance and
                    space.arc(pose, -sweep, k, planning=True) is not None):
                self.commit = None
                self.follow_anchor = None
                if self.avoid_started is None:
                    self.avoid_started = now
                return self._command(-speed, -speed*k, measured_v, measured_w, 'avoid', 0, ())
        # Normal road/lane following can pass through if its complete near-term sweep is known free.
        if preferred is not None:
            v, w = preferred
            if v == 0. and w != 0. and not attempt_expired:
                self.command = (0., 0.)
                # A continuing pivot already passed the disk check above.
                if (not math.isfinite(w) or not space.front_clear(pose) or
                        (not rotating and not space.pivot_clear(pose, stop_d))):
                    return Decision(state='pivot_blocked')
                return self._pivot(w, measured_v, measured_w)
            if v > 0:
                # Keep the first metre of rejoining at avoidance speed. A new
                # obstruction must not force a sharp arc at cruise speed.
                v = min(v, c.cruise_speed)
                if self.history:
                    v = min(v, c.forward_speed)
                k = preferred[1]/preferred[0]
                # A short clear corridor is not evidence we have escaped a cul-de-sac.
                # Rejoining requires a longer checked sweep, otherwise we'd alternate
                # backing out and immediately driving back into the same dead end.
                horizon = min(math.dist(pose[:2], goal), 4.5) if self.mode == 'avoid' else 1.2
                # Validate braking at the REQUESTED speed before acceleration.
                target_stop = v*(scan_age+c.latency) + v*v/(2*c.deceleration)
                # A clear arc that circles around a nearby goal is not route
                # recovery. Let local search choose a manoeuvre that approaches it.
                progress_pose = advance(pose, min(c.step, distance), k)
                approaches = math.dist(progress_pose[:2], goal) < distance-.01
                command_clear = (abs(k) <= 1/c.radius + 1e-6 and
                                 space.arc(pose, max(1.2, stop_d+.5, target_stop+.1),
                                           k, planning=True) is not None)
                rejoin_clear = (self.mode != 'avoid' or
                                (command_clear and self._rejoin_clear(space, pose, goal, horizon)))
                if approaches and command_clear and rejoin_clear:
                    self.commit = None
                    self.avoid_started = None
                    if self.follow_anchor is None:
                        self.follow_anchor = world[:2]
                    elif math.dist(world[:2], self.follow_anchor) > 1.:
                        self.reverse_distance = 0.
                        self.history.clear()
                    return self._command(v, v*k, measured_v, measured_w, 'following', 0, ())
        if attempt_expired:
            self.command = (0., 0.)
            return Decision(state='escape_timeout')
        self.follow_anchor = None
        if self.avoid_started is None:
            self.avoid_started = now
        # The motor ramp preserves the requested curvature even when slowing.
        # Brake on the already checked curve before changing to a tight detour.
        if measured_v > c.forward_speed:
            self.command = (0., 0.)
            self.commit = None
            self.mode = 'avoid'
            return Decision(state='gear_stop')
        # Execute only a short piece, but revalidate it against every new scan.
        # This prevents 10 Hz left/right dithering and bounds CPU on the Pi.
        if self.commit is not None:
            origin, direction, k, length = self.commit
            travelled = math.dist(world[:2], origin)
            if travelled < length and (direction > 0 or reverse_ok):
                distance = direction * max(c.step, .35-travelled)
                if space.arc(pose, distance, k, planning=True, detour=True) is not None:
                    speed = c.forward_speed if direction > 0 else -c.reverse_speed
                    return self._command(speed, speed*k, measured_v, measured_w, 'avoid', 0, ())
            self.commit = None
        bearing = math.atan2(gy, gx)
        # Compare sides on approach, including a straight lead-in. Once
        # we have moved sideways out of the original track, penalizing a
        # turn back toward the obstacle would also penalize rejoining.
        choosing_side = abs(bearing) < math.radians(30)
        if self.history and self.mode == 'avoid':
            heading = world[2]+bearing
            ox, oy = self.history[0]
            lateral = (world[1]-oy)*math.cos(heading) - (world[0]-ox)*math.sin(heading)
            choosing_side &= abs(lateral) < c.half_width+c.lateral_margin
        advantage = space.corridor_advantage(pose, goal) if choosing_side else 0.
        if abs(advantage) < .10:
            advantage = 0.
        if preferred is not None:
            angle = self._detour_turn(space, pose, goal, bearing, stop_d, advantage)
            if angle is not None:
                self.mode = 'avoid'
                self._record_visit(world)
                self.pivot_yaw = wrap(world[2]+angle)
                return self._pivot(math.copysign(c.pivot_rate, angle), measured_v, measured_w)
        start = tuple(pose)
        rotation = world[2]-start[2]
        cs, sn = math.cos(rotation), math.sin(rotation)

        def world_xy(point):
            dx, dy = point[0]-start[0], point[1]-start[1]
            return (world[0]+cs*dx-sn*dy, world[1]+sn*dx+cs*dy)

        initial_h = math.dist(start[:2], goal)
        heap = [(initial_h, 0, start, 0., None, ())]
        costs = {self._key(start): 0.}
        counter = 0
        best = None
        best_score = math.inf
        deadline = time.monotonic() + c.budget_s
        directions = (1, -1) if reverse_ok else (1,)
        while heap and counter < c.max_nodes and time.monotonic() < deadline:
            _, _, p, cost, first, path = heapq.heappop(heap)
            if cost > costs.get(self._key(p), math.inf) + 1e-8:
                continue
            distance_goal = math.dist(p[:2], goal)
            if first is not None:
                # Revisited endpoints are discouraged so a dead end can lead to backing out.
                endpoint_world = world_xy(p)
                visits = sum(max(0., 1.-math.dist(endpoint_world, q)/.7) for q in self.history)
                score = distance_goal + .12*cost + 1.2*visits
                if score < best_score:
                    best_score, best = score, (first, path)
                if distance_goal < .35:
                    best = (first, path)
                    break
            for direction in directions:
                for k in (0., -1/c.radius, 1/c.radius):
                    q = space.arc(p, direction*c.step, k, planning=True, detour=True)
                    if q is None:
                        continue
                    # Do not undo the last reverse manoeuvre in a dead end.
                    # Normal rejoining above is still allowed on a clear route.
                    if first is None and self.gear < 0 and reverse_ok and direction > 0:
                        # The controller replans after 25 cm. Checking only the
                        # full 40 cm arc misses a return to the last gear change.
                        endpoint = world_xy(q)
                        executed = world_xy(advance(p, min(.25, c.step), k))
                        if any(math.dist(endpoint, h) < .20 or math.dist(executed, h) < .15
                               for h in self.history):
                            continue
                    new_cost = cost + c.step*(1. if direction > 0 else 1.35)
                    # If a pivot is unavailable, also prefer the open side
                    # when choosing between otherwise similar forward arcs.
                    if first is None and direction > 0 and k*advantage < 0:
                        new_cost += min(c.step, .5*abs(advantage))
                    if path and direction != path[-1][3]:
                        new_cost += .5
                    key = self._key(q)
                    if new_cost >= costs.get(key, math.inf):
                        continue
                    costs[key] = new_cost
                    counter += 1
                    first_action = first if first is not None else (direction, k)
                    new_path = path + ((*q, direction),)
                    heapq.heappush(heap, (new_cost+math.dist(q[:2], goal), counter, q, new_cost, first_action, new_path))
        if best is None:
            self.command = (0., 0.)
            return Decision(state='blocked', nodes=counter)
        direction, k = best[0]
        speed = c.forward_speed if direction > 0 else -c.reverse_speed
        # Keep search speed conservative and ensure a stop can fit inside the checked first primitive.
        d = abs(speed)*(scan_age+c.latency) + speed**2/(2*c.deceleration)
        if space.arc(start, direction*max(c.step, d), k, planning=True, detour=True) is None:
            self.command = (0., 0.)
            return Decision(state='blocked', nodes=counter)
        self._record_visit(world)
        self.commit = (world[:2], direction, k, .25)
        return self._command(speed, speed*k, measured_v, measured_w, 'avoid', counter, best[1])

    def _command(self, v, w, measured_v, measured_w, mode, nodes, path):
        direction = 1 if v > 0 else -1
        opposite_motion = v*measured_v < -.001
        rotating_at_rest = abs(measured_v) < .03 and abs(measured_w) > .05
        if opposite_motion or rotating_at_rest or (self.gear and direction != self.gear and
                                                  (abs(measured_v) > .03 or abs(measured_w) > .05)):
            self.command = (0., 0.)
            self.mode = mode
            return Decision(state='gear_stop', nodes=nodes)
        self.gear = direction
        self.command = (v, w)
        self.mode = mode
        return Decision(v, w, mode, nodes, tuple(path))
