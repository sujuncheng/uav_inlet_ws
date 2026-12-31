"""Acquire one static station, then guide solely from map-frame navigation."""
from collections import deque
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
    framing_xy: tuple = ()  # optional camera-centering goal from the same image


STOP = (0., 0., 0., 0.)


@dataclass(frozen=True)
class Decision:
    action: str
    error: float
    height: float
    yaw_error: float
    velocity: tuple = STOP  # map vx, vy, vz (m/s), yaw rate (rad/s)
    detail: str = ""
    reference: tuple = ()  # map x, y, z, yaw (radians), None means no yaw target


class Guidance:
    """One immutable station in map. Only incoming navigation drives the control loop."""
    def __init__(self, params, nav, stamp, now):
        self.p = params
        self.origin = (nav.x, nav.y)
        self.start_yaw = nav.yaw
        self.last_sample = stamp
        self.last_valid = self.started = now
        self.lock = self.locked_at = None
        self.reference = None
        self.samples = []
        self.hints = deque(maxlen=2)
        self.coarse_started = None
        # Survives a horizontal correction or navigation pause after descent starts.
        self.descent_started = False
        self._reset_motion()

    def _reset_motion(self):
        self.stage = None
        self.descending = False
        self.nav_count = 0

    def check_timeout(self, now):
        if self.lock is not None:
            return "position approach timeout" if now-self.locked_at >= self.p.track_timeout_s else ""
        if now - self.started >= self.p.timeout_s:
            return "visual acquisition timeout"
        if self.coarse_started is not None and now - self.coarse_started >= self.p.coarse_timeout_s:
            return "coarse alignment timeout (need stable UDLR)"
        if now - self.last_valid >= self.p.lost_timeout_s:
            return "visual target lost (need stable UDLR before lock)"
        return ""

    def same_target(self, fix, ref):
        return (distance(fix.center, ref.center) <= self.p.max_target_shift_m
                and abs(wrap(fix.yaw - ref.yaw)) <= math.radians(self.p.max_target_yaw_shift_deg))

    def _new_sample(self, fix, stamp, min_codes):
        if (fix is None or not all(map(math.isfinite, (*fix.center, fix.stamp, fix.yaw)))
                or fix.stamp <= self.last_sample or not 0 <= stamp - fix.stamp <= self.p.observation_max_age_s
                or not 0 < fix.mask <= 15 or bin(fix.mask).count("1") < min_codes):
            return False
        self.last_sample = fix.stamp
        return True

    def _target(self, fix):
        yaw = wrap(fix.yaw + math.radians(self.p.yaw_offset_deg)) if self.p.align_yaw else self.start_yaw
        ox, oy = rotate(self.p.outlet_xy_m, yaw)
        return fix.center[0]-ox, fix.center[1]-oy, yaw

    def _inside(self, fix, nav):
        p = self.p
        return (nav.tilt <= math.radians(p.max_tilt_deg)
                and distance(self._target(fix)[:2], self.origin) <= p.capture_radius_m
                and distance((nav.x, nav.y), self.origin) <= p.capture_radius_m
                and p.min_height_m <= nav.z - fix.center[2] <= p.max_height_m)

    def _errors(self, fix, nav):
        x, y, z = fix.center
        target_yaw = self._target(fix)[2]
        # After the first downward Z reference, yaw is telemetry only. The XY
        # target stays fixed even with a nonzero outlet offset and yaw drift.
        ox, oy = rotate(self.p.outlet_xy_m, target_yaw if self.descent_started else nav.yaw)
        return math.hypot(x-nav.x-ox, y-nav.y-oy), nav.z-z, wrap(target_yaw - nav.yaw)

    def acquire(self, fix, nav, settled, stamp, now):
        """Require a time-spanning cluster of four-code images after the last waypoint."""
        p = self.p
        if self.lock is not None:
            return
        if not settled or nav.speed > p.max_speed_mps or nav.tilt > math.radians(p.max_tilt_deg):
            self.samples.clear()
            return
        # Check capture spacing between images, not between an old image and
        # a control tick. Otherwise decoding time is charged against the gap too.
        if self.samples and now-self.last_valid > p.observation_max_age_s:
            self.samples.clear()
        if not self._new_sample(fix, stamp, 4) or not self._inside(fix, nav):
            return
        if self.samples and fix.stamp-self.samples[-1].stamp > p.observation_max_age_s:
            self.samples.clear()
        if any(not self.same_target(fix, other) for other in self.samples):
            return
        self.samples.append(fix)
        self.last_valid = now
        n = len(self.samples)
        if n < p.stable_frames or fix.stamp - self.samples[0].stamp < p.stable_time_s:
            return
        center = tuple(math.fsum(values)/n for values in zip(*(s.center for s in self.samples)))
        yaw = math.atan2(math.fsum(math.sin(s.yaw) for s in self.samples),
                         math.fsum(math.cos(s.yaw) for s in self.samples))
        target = Fix(fix.stamp, center, yaw, fix.mask)
        if self._inside(target, nav):
            self.lock, self.locked_at = target, now
            return Decision("ACQUIRED", *self._errors(target, nav))

    def seek(self, fix, nav, settled, stamp, now):
        """Prefer four real tags. Only consistent, recent partial frames may guide XY."""
        p = self.p
        acquired = self.acquire(fix, nav, settled, stamp, now)
        if self.samples or not settled or (fix is not None and fix.mask == 15):
            self.hints.clear()
            return acquired
        if self.hints and (stamp-self.hints[-1].stamp > p.observation_max_age_s
                           or now-self.last_valid > p.observation_max_age_s):
            self.hints.clear()
        if fix is not None:
            if (len(fix.framing_xy) != 2 or not all(map(math.isfinite, fix.framing_xy))
                    or not self._new_sample(fix, stamp, 2) or not self._inside(fix, nav)
                    or distance(fix.framing_xy, fix.center[:2]) > p.capture_radius_m):
                self.hints.clear()
                return
            if self.hints and (not self.same_target(fix, self.hints[-1])
                               or distance(fix.framing_xy, self.hints[-1].framing_xy) > p.max_target_shift_m):
                self.hints.clear()
            self.hints.append(fix)
            self.last_valid = now
        if len(self.hints) < 2 or not self._inside(self.hints[-1], nav):
            return
        if self.coarse_started is None:
            self.coarse_started = now
        # Center the view, not the payload outlet. The optical axis can be offset
        # from base_link. Limit the goal to the capture area around the last point.
        x, y = self.hints[-1].framing_xy
        ox, oy = self.origin
        scale = min(1., p.capture_radius_m / max(1e-9, math.hypot(x-ox, y-oy)))
        dx, dy = ox + (x-ox)*scale - nav.x, oy + (y-oy)*scale - nav.y
        error = math.hypot(dx, dy)
        if error <= .015:
            return
        gain = min(p.xy_gain, p.max_xy_mps/error, p.coarse_max_xy_mps/error)
        return Decision("CENTER", error, nav.z - self.hints[-1].center[2], 0.,
                        (gain*dx, gain*dy, 0., 0.))

    def safe_to_start(self, nav):
        return self.lock is not None and self._inside(self.lock, nav)

    def start_reference(self, nav, pose_stamp):
        """Initialize from the measured hover after the controller handover."""
        if self.lock is None:
            raise RuntimeError("tracking without a station lock")
        if self.reference is None:
            self.reference = (nav.x, nav.y, nav.z, nav.yaw)
        self.ref_stamp = pose_stamp
        return self.reference

    def _stable(self, stage, pose_stamp):
        # Count distinct pose samples, never control-loop ticks.
        if self.stage != stage:
            self.stage, self.first_pose, self.last_pose = stage, pose_stamp, pose_stamp
            self.nav_count = 1
        elif pose_stamp > self.last_pose:
            self.nav_count += 1
            self.last_pose = pose_stamp
        return (self.nav_count >= self.p.stable_frames
                and pose_stamp - self.first_pose >= self.p.track_stable_time_s)

    def touchdown(self, nav):
        """After the regular handoff gate, close XY on the lock in OFFBOARD velocity mode."""
        p = self.p
        error, height, yaw_error = self._errors(self.lock, nav)
        x, y, _ = self._target(self.lock)
        dx, dy = x - nav.x, y - nav.y
        # No yaw input. Keep the correction small and brake vertical travel on a lateral excursion.
        limit = min(p.max_xy_mps, p.coarse_max_xy_mps)
        gain = min(p.xy_gain, limit / max(math.hypot(dx, dy), 1e-9))
        vz = -p.touchdown_speed_mps if error <= p.pause_xy_m else 0.
        return Decision("TOUCHDOWN", error, height, yaw_error, (gain*dx, gain*dy, vz, 0.))

    def track(self, nav, pose_stamp, *, fresh):
        """Advance a bounded map position, keeping the locked target fixed."""
        if self.reference is None:
            self.start_reference(nav, pose_stamp)
        p = self.p
        error, height, yaw_error = self._errors(self.lock, nav)
        dt = min(.10, max(0., pose_stamp - self.ref_stamp))
        self.ref_stamp = pose_stamp
        if not fresh or not self._inside(self.lock, nav):
            self._reset_motion()
            reason = "waiting for fresh navigation" if not fresh else "outside approach envelope"
            self.reference = (nav.x, nav.y, nav.z, None if self.descent_started else nav.yaw)
            return Decision("HOLD", error, height, yaw_error, detail=reason, reference=self.reference)

        tx, ty, target_yaw = self._target(self.lock)
        x, y, z, yaw = self.reference
        dx, dy = tx-x, ty-y
        remaining = math.hypot(dx, dy)
        ratio = min(1., p.max_xy_mps*dt/max(remaining, 1e-9))
        x, y = x+ratio*dx, y+ratio*dy
        if not self.descent_started:
            limit = math.radians(p.max_yaw_rate_deg_s)*dt
            yaw = wrap(yaw + max(-limit, min(limit, wrap(target_yaw-yaw))))
        yaw_ok = self.descent_started or abs(yaw_error) <= math.radians(p.yaw_tolerance_deg)
        slow = nav.speed <= p.track_max_speed_mps
        # A small rebound near the start threshold must not cancel descent.
        # On a real excursion brake at measured Z, not at a lower, leading setpoint.
        if self.descending and error > p.pause_xy_m:
            self._reset_motion()
            z = nav.z
        floor = self.lock.center[2] + p.handoff_height_m
        action, detail = "ALIGN", ""
        if not self.descending:
            if error > p.xy_tolerance_m:
                detail = "xy"
            elif not yaw_ok:
                detail = "yaw"
            elif not slow:
                detail = "speed"
            elif remaining > p.max_xy_mps*dt + 1e-6:
                detail = "position reference"
            if detail:
                self._reset_motion()
            elif self._stable("DESCEND", pose_stamp):
                self.descending = True
            else:
                detail = "stabilizing"

        if self.descending:
            # Do not integrate elapsed pauses, or move more than 15 cm ahead
            # of a lagging vehicle. An already low start never requests a climb.
            if z > floor:
                z = min(z, max(floor, z-p.max_descent_mps*dt, nav.z-.15))
                self.descent_started = True
                yaw = None
            if z > floor + 1e-6 or height > p.handoff_height_m + .05:
                # A rebound must break a previous run of stable LAND samples.
                self.stage, self.nav_count = None, 0
                action = "DESCEND"
            else:
                action = "SETTLE"
                if error > p.final_xy_tolerance_m:
                    detail = "final xy"
                elif not slow:
                    detail = "speed"
                elif not yaw_ok:
                    detail = "yaw"
                if detail:
                    self.stage, self.nav_count = None, 0
                elif self._stable("LAND", pose_stamp):
                    action = "LAND"
                else:
                    detail = "stabilizing"
        self.reference = (x, y, z, yaw)
        return Decision(action, error, height, yaw_error, detail=detail, reference=self.reference)
