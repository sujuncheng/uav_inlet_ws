"""Bounded visual velocity control with separate acquisition and landing gates. No ROS or I/O in this module."""
from dataclasses import dataclass
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(xy, yaw):
    x, y = xy
    c, s = math.cos(yaw), math.sin(yaw)
    return x*c - y*s, x*s + y*c


def distance(a, b):
    return math.sqrt(sum((x-y)**2 for x, y in zip(a, b)))


@dataclass(frozen=True)
class Nav:
    x: float
    y: float
    z: float
    yaw: float
    tilt: float
    speed: float


@dataclass(frozen=True)
class Fix:
    stamp: float
    center: tuple
    yaw: float
    mask: int


STOP = (0., 0., 0., 0.)


@dataclass(frozen=True)
class Decision:
    action: str
    error: float
    height: float
    yaw_error: float
    velocity: tuple = STOP  # map vx, vy, vz (m/s), yaw rate (rad/s)


class Guidance:
    def __init__(self, params, nav, stamp, now):
        self.p = params
        self.origin = (nav.x, nav.y)
        self.start_yaw = nav.yaw
        self.last_sample = stamp
        self.last_valid = self.started = now
        self.lock = None
        self.clear()

    def clear(self):
        self.first = self.window = None
        self.count = 0
        self.descending = False

    def check_timeout(self, now):
        if now - self.started >= self.p.timeout_s:
            return "visual approach timeout"
        if now - self.last_valid >= self.p.lost_timeout_s:
            return "visual target lost"
        return ""

    def same_target(self, fix, ref):
        return (distance(fix.center, ref.center) <= self.p.max_target_shift_m
                and abs(wrap(fix.yaw - ref.yaw)) <= math.radians(self.p.max_target_yaw_shift_deg))

    def stable(self, stage, fix):
        if stage != self.window or self.first is None or not self.same_target(fix, self.first):
            self.window, self.first, self.count = stage, fix, 0
        self.count += 1
        return self.count >= self.p.stable_frames and fix.stamp - self.first.stamp >= self.p.stable_time_s

    def update(self, fix, nav, settled, stamp, now, tracking=False):
        p = self.p
        if (fix is None or not all(map(math.isfinite, (*fix.center, fix.stamp, fix.yaw)))
                or fix.stamp <= self.last_sample or not 0 <= stamp - fix.stamp <= p.observation_max_age_s
                or not 0 < fix.mask <= 15 or bin(fix.mask).count("1") < p.min_codes
                or nav.tilt > math.radians(p.max_tilt_deg)
                or (self.lock and not self.same_target(fix, self.lock))):
            self.clear()
            return None
        if (fix.stamp - self.last_sample > p.observation_max_age_s
                or now - self.last_valid > p.observation_max_age_s):
            self.clear()
        self.last_sample = fix.stamp
        yaw = wrap(fix.yaw + math.radians(p.yaw_offset_deg)) if p.align_yaw else self.start_yaw
        ox, oy = rotate(p.outlet_xy_m, yaw)
        x, y, z = fix.center
        target = (x-ox, y-oy)
        height = nav.z - z
        if (distance(target, self.origin) > p.capture_radius_m
                or distance((nav.x, nav.y), self.origin) > p.capture_radius_m
                or not p.min_height_m <= height <= p.max_height_m):
            self.clear()
            return None
        self.last_valid = now
        dx, dy = target[0]-nav.x, target[1]-nav.y
        cur_x, cur_y = rotate(p.outlet_xy_m, nav.yaw)
        error = math.hypot(x-nav.x-cur_x, y-nav.y-cur_y)
        yaw_error = wrap(yaw - nav.yaw)
        slow = nav.speed <= p.max_speed_mps
        if not tracking:
            if not settled or not slow:
                self.clear()
            elif self.stable("ACQUIRE", fix):
                self.lock = fix
                self.clear()
                return Decision("ACQUIRED", error, height, yaw_error)
            return None

        # Bound the frame-to-frame motion of the same station. The whole window
        # must independently pass the stability gate before descent and landing.
        self.lock = fix
        gain = min(p.xy_gain, p.max_xy_mps / max(1e-9, math.hypot(dx, dy)))
        limit = math.radians(p.max_yaw_rate_deg_s)
        yaw_rate = max(-limit, min(limit, 1.6*yaw_error))
        action, vz = "ALIGN", 0.0
        if error > p.xy_tolerance_m or abs(yaw_error) > math.radians(p.yaw_tolerance_deg):
            self.clear()
        elif height > p.handoff_height_m + 0.025:
            if self.descending or (slow and self.stable("DESCEND", fix)):
                self.descending = True
                action = "DESCEND"
                vz = -min(p.max_descent_mps, 1.2*(height - p.handoff_height_m))
            elif not slow:
                self.clear()
        else:
            self.descending = False
            action = "SETTLE"
            if not slow or error > p.final_xy_tolerance_m:
                self.clear()
            elif self.stable("LAND", fix):
                return Decision("LAND", error, height, yaw_error)
        return Decision(action, error, height, yaw_error, (gain*dx, gain*dy, vz, yaw_rate))
