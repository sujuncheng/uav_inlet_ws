"""Static landing target, visual cross-checks and bounded map-frame guidance."""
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
CONFLICT = "observation disagrees with locked target"


@dataclass(frozen=True)
class Decision:
    action: str
    error: float
    height: float
    yaw_error: float
    velocity: tuple = STOP  # map vx, vy, vz (m/s), yaw rate (rad/s)
    detail: str = ""


class Guidance:
    """One immutable station in map. Only incoming navigation drives the control loop."""
    def __init__(self, params, nav, stamp, now):
        self.p = params
        self.origin = (nav.x, nav.y)
        self.start_yaw = nav.yaw
        self.last_sample = stamp
        self.last_valid = self.started = now
        self.lock = None
        self.samples = []
        self.hints = deque(maxlen=2)
        self.coarse_started = None
        self.reviews = deque(maxlen=params.review_frames)
        self.hold_reason = ""
        self.conflict = None
        self.new_review = False
        self._reset_motion()

    def _reset_motion(self):
        self.stage = None
        self.descending = False
        self.nav_count = 0

    def check_timeout(self, now):
        if now - self.started >= self.p.timeout_s:
            return "visual approach timeout"
        if (self.lock is None and self.coarse_started is not None
                and now - self.coarse_started >= self.p.coarse_timeout_s):
            return "coarse alignment timeout (need stable UDLR)"
        if now - self.last_valid >= self.p.lost_timeout_s:
            if self.hold_reason == CONFLICT:
                return "visual target inconsistent with lock"
            if self.lock is None:
                return "visual target lost (need stable UDLR before lock)"
            return "visual target lost"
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
        ox, oy = rotate(self.p.outlet_xy_m, nav.yaw)
        return (math.hypot(x-nav.x-ox, y-nav.y-oy), nav.z-z,
                wrap(self._target(fix)[2] - nav.yaw))

    def acquire(self, fix, nav, settled, stamp, now):
        """Require a time-spanning cluster of four-code images after the last waypoint."""
        p = self.p
        if self.lock is not None:
            return
        if not settled or nav.speed > p.max_speed_mps or nav.tilt > math.radians(p.max_tilt_deg):
            self.samples.clear()
            return
        if self.samples and (now-self.last_valid > p.observation_max_age_s
                             or stamp-self.samples[-1].stamp > p.observation_max_age_s):
            self.samples.clear()
        if not self._new_sample(fix, stamp, 4) or not self._inside(fix, nav):
            return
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
            self.lock = target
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

    def suspend(self, reason):
        """A conflict or an expired review needs new evidence, never a replacement lock."""
        self.hold_reason = reason
        self.new_review = False
        self.reviews.clear()
        self._reset_motion()

    def _fresh(self, stamp, now):
        last = self.reviews[-1] if self.reviews else self.lock
        age = self.p.observation_max_age_s
        return now - self.last_valid <= age and 0 <= stamp - last.stamp <= age

    def review(self, fix, stamp, now):
        """Ordinary decode misses do not renew or invalidate the previous good measurement."""
        self.new_review = False
        if self.lock is None or self.check_timeout(now) or not self._new_sample(fix, stamp, self.p.min_codes):
            return
        if not self.same_target(fix, self.lock):
            self.suspend(CONFLICT)
            self.conflict = (distance(fix.center, self.lock.center),
                             math.degrees(wrap(fix.yaw - self.lock.yaw)))
            return
        if not self.hold_reason and not self._fresh(stamp, now):
            self.suspend("visual review expired")
        if self.reviews and fix.stamp - self.reviews[-1].stamp > self.p.observation_max_age_s:
            self.reviews.clear()
        self.reviews.append(fix)
        self.new_review = True
        self.last_valid = now
        if len(self.reviews) >= self.p.review_frames:
            self.hold_reason = ""

    def _stable(self, stage, pose_stamp):
        # Count actual navigation updates, never loop iterations or repeated image stamps.
        if self.stage != stage:
            self.stage, self.first_pose, self.last_pose = stage, pose_stamp, pose_stamp
            self.nav_count = 1
        elif pose_stamp > self.last_pose:
            self.nav_count += 1
            self.last_pose = pose_stamp
        return (self.nav_count >= self.p.stable_frames
                and pose_stamp - self.first_pose >= self.p.stable_time_s)

    def _confirmed(self, nav, tolerance):
        if len(self.reviews) < self.p.review_frames:
            return False
        for fix in self.reviews:
            error, _, yaw_error = self._errors(fix, nav)
            if (not self._inside(fix, nav) or error > tolerance
                    or abs(yaw_error) > math.radians(self.p.yaw_tolerance_deg)):
                return False
        return True

    def track(self, nav, pose_stamp, stamp, now):
        """Recompute commands against the frozen map target even between images."""
        if self.lock is None:
            raise RuntimeError("tracking without a station lock")
        p = self.p
        new_review, self.new_review = self.new_review, False
        error, height, yaw_error = self._errors(self.lock, nav)
        if not self._inside(self.lock, nav):
            self.suspend("outside approach envelope")
        elif not self.hold_reason and not self._fresh(stamp, now):
            self.suspend("visual review expired")
        if self.hold_reason:
            return Decision("HOLD", error, height, yaw_error, STOP, self.hold_reason)

        x, y, _ = self._target(self.lock)
        dx, dy = x-nav.x, y-nav.y
        gain = min(p.xy_gain, p.max_xy_mps / max(1e-9, math.hypot(dx, dy)))
        limit = math.radians(p.max_yaw_rate_deg_s)
        yaw_rate = max(-limit, min(limit, 1.6*yaw_error))
        action, vz = "ALIGN", 0.0
        slow = nav.speed <= p.max_speed_mps
        # Finish the descent inside the handoff band. A small height rebound
        # must not switch a stationary aircraft straight back into ALIGN.
        stop_above = 0.010 if self.descending else 0.025
        if error > p.xy_tolerance_m or abs(yaw_error) > math.radians(p.yaw_tolerance_deg):
            self._reset_motion()
        elif height > p.handoff_height_m + stop_above:
            if self.descending or (slow and self._stable("DESCEND", pose_stamp) and new_review
                                   and self._confirmed(nav, p.xy_tolerance_m)):
                self.descending = True
                action = "DESCEND"
                vz = -min(p.max_descent_mps, 1.2*(height - p.handoff_height_m))
            elif not slow:
                self._reset_motion()
        else:
            self.descending = False
            action = "SETTLE"
            if not slow or error > p.final_xy_tolerance_m:
                self._reset_motion()
            elif (self._stable("LAND", pose_stamp) and new_review
                  and self._confirmed(nav, p.final_xy_tolerance_m)
                  and self.reviews[0].stamp >= self.first_pose):
                return Decision("LAND", error, height, yaw_error)
        return Decision(action, error, height, yaw_error, (gain*dx, gain*dy, vz, yaw_rate))
