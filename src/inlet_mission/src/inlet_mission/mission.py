"""Single-owner flight and release state machine. Times are monotonic unless marked ROS."""
from dataclasses import dataclass
import math

from .guidance import Guidance, Nav, STOP, distance, rotate, wrap

GROUND, AIR = 1, 2  # mavros_msgs/ExtendedState
TERMINAL_CTRL = ("LINK_LOST", "RELEASED", "DISARMED", "LAND_FAILED")
POSITION = ("ROUTE", "VISUAL")
SWITCH = ("PAUSING", "RESUMING")
STREAM = {"COARSE": "VEL_CTRL", "TRACK": "POSE_REF", "TOUCHDOWN": "VEL_CTRL"}
FLIGHT = POSITION + SWITCH + tuple(STREAM)
INF = float("inf")


@dataclass(frozen=True)
class Goal:
    stamp_ns: int
    frame: str
    waypoint: tuple
    label: str


@dataclass(frozen=True)
class Command:
    kind: str
    data: object = None


class Mission:
    """All callbacks and tick() must be serialized by the adapter."""
    def __init__(self, route, settings, now, release_id, *, manual_start=False):
        if settings.release_enabled and settings.release.angles_deg is None:
            raise ValueError("启用投放前必须加载底座舵机档案")
        self.route, self.cfg = route, settings
        self.phase = "WAIT"
        self.reason = ""
        self.ctrl, self.ready, self.arrived = "", False, False
        self.times, self.stamps = {}, {}
        self.connected = self.armed = False
        self.mode = ""
        self.landed_state = 0
        self.pose, self.speed = None, INF
        self.camera_ready = False
        self.camera_issue = "未收到 /inlet/observation"
        self.wait_reasons = ()
        self.manual_start = manual_start
        self.waiting_for_pilot = False
        self.pending = None
        self.switch_at = self.stream_at = -INF
        self.switched = self.stream_owned = False
        self.stream_stamp = 0
        self.start = now
        self.index = 0
        self.goal = self.guide = self.decision = None
        self.accepted = self.reached = False
        self.accepted_at = self.sent = self.heartbeat_at = -INF
        self.retries = 0
        self.land_at = self.land_ros = self.delay_at = self.release_at = None
        self.land_accepted = self.emergency = self.disarmed = False
        self.touchdown_at = self.descent_ros = None
        self.offboard_disarm = False
        self.lowest = INF
        self.inhibit = ""
        self.release_id = release_id

    @property
    def done(self):
        return self.phase in ("FAILED", "COMPLETE")

    @property
    def terminal_state(self):
        # Base reserves LANDED for a flight that entered AUTO.LAND. Only the
        # explicitly requested ground-disarm transaction may accept DISARMED.
        return "DISARMED" if self.offboard_disarm else "LANDED"

    def fail(self, reason):
        if not self.done:
            self.phase, self.reason = "FAILED", reason

    def controller(self, field, value, now):
        self.times[field] = now
        if field == "state":
            self.ctrl = value
            requested_stop = self.offboard_disarm and value == "DISARMED"
            if (value in TERMINAL_CTRL and not requested_stop) or (value == "PAUSED" and self.phase not in SWITCH):
                self.fail("controller " + value)
            elif self.phase == "WAIT" and value in ("LANDING", "LANDED", "VEL_CTRL", "POSE_CTRL", "POSE_REF"):
                self.fail("controller busy or terminal: " + value)
            elif self.phase in POSITION and value != "POSE_CTRL":
                if not (value == "HOVER" and self.index == 0 and not self.accepted and not self.guide):
                    self.fail("unexpected controller state: " + value)
            elif self.phase == "PAUSING" and value not in (self.pause_from, "PAUSED"):
                self.fail("pause interrupted")
            elif self.phase == "RESUMING" and value not in ("PAUSED", "HOVER"):
                self.fail("resume interrupted")
            elif self.phase in STREAM:
                if value == STREAM[self.phase]:
                    self.stream_owned = True
                elif value != "HOVER" or self.stream_owned:
                    self.fail("lost control of " + STREAM[self.phase] + ": " + value)
            elif self.phase == "LANDING" and self.offboard_disarm:
                if value not in ("VEL_CTRL", "DISARMED"):
                    self.fail("ground disarm interrupted: " + value)
            elif self.phase == "LANDING" and value not in (
                    "POSE_CTRL" if self.emergency else "POSE_REF", "LANDING", "LANDED"):
                self.fail("interrupted landing: " + value)
            elif self.phase == "DELAY" and value != self.terminal_state:
                self.fail("lost " + self.terminal_state + " during delay")
        elif field == "ready":
            self.ready = value
            if self.phase in FLIGHT and self.phase not in SWITCH and not value:
                self.fail("flight authority revoked")
        elif field == "arrived":
            self.arrived = value
            if not value and self.phase == "VISUAL":
                self.guide.samples.clear()
                self.guide.hints.clear()

    def receipt(self, kind, stamp_ns, now):
        if self.phase not in POSITION or not self.goal or self.goal.stamp_ns != stamp_ns:
            return
        if kind in ("rejected", "cancelled"):
            self.fail("goal " + kind)
        elif kind == "accepted" and not self.accepted:
            self.accepted, self.accepted_at = True, now
        elif kind == "reached":
            self.reached = True

    def _sample(self, key, stamp, ros, now, limit):
        if (not math.isfinite(stamp) or stamp <= self.stamps.get(key, 0.0)
                or not -0.10 <= ros - stamp < limit):
            return False
        self.stamps[key], self.times[key] = stamp, now
        return True

    def _fresh(self, key, now, ros, limit):
        return (0 <= now - self.times.get(key, -INF) < limit
                and -0.10 <= ros - self.stamps.get(key, -INF) < limit)

    def fcu(self, connected, armed, mode, stamp, ros, now):
        if not connected:
            self.connected = False
            if self.phase not in ("WAIT", "ACK"):
                self.fail("FCU disconnected")
            return
        if self.disarmed and armed:
            self.fail("re-armed after landing")
            return
        if not self._sample("fcu", stamp, ros, now, 2.5):
            return
        self.connected, self.armed, self.mode = True, armed, mode
        if self.phase in FLIGHT and (not armed or mode != "OFFBOARD"):
            self.fail("no armed OFFBOARD")
        if self.phase == "LANDING":
            if not armed and stamp > self.land_ros:
                self.disarmed = True
            elif armed and mode != "OFFBOARD" and (self.offboard_disarm or mode != "AUTO.LAND"):
                self.fail("unexpected flight mode during landing")

    def ground(self, value, stamp, ros, now):
        if (self.phase == "DELAY" or self.offboard_disarm) and value != GROUND:
            self.fail("ground confirmation withdrawn")
            return
        if self._sample("ground", stamp, ros, now, 2.5):
            self.landed_state = value

    def position(self, pose, stamp, ros, now):
        if all(map(math.isfinite, pose)) and self._sample("pose", stamp, ros, now, 0.5):
            if self.phase in SWITCH + tuple(STREAM):
                # PoseStamped has no estimator reset counter. Check every adjacent pair,
                # including changes between two control ticks and during mode handover.
                p = self.cfg.approach
                if (distance(pose[:3], self.pose[:3]) > p.max_pose_step_m
                        or abs(wrap(pose[3] - self.pose[3])) > math.radians(p.max_yaw_step_deg)):
                    reason = "map pose jump after target lock" if self.guide.lock else "map pose jump during framing"
                    self.guide.lock = None
                    return self.fail(reason)
            self.pose = pose
            if self.phase in ("TOUCHDOWN", "LANDING", "DELAY") and not self.emergency:
                self._check_landing(pose)

    def _check_landing(self, pose):
        # A violation stays latched even if a later sample looks normal.
        x, y, z, heading, tilt = pose
        cx, cy, cz = self.guide.lock.center
        ox, oy = rotate(self.cfg.approach.outlet_xy_m, heading)
        limits = self.cfg.release
        h = z - cz
        self.lowest = min(h, self.lowest)
        offset = math.hypot(x+ox-cx, y+oy-cy)
        if offset > limits.capture_radius_m:
            self.inhibit = f"outside pusher capture radius: {offset:.3f} m > {limits.capture_radius_m:.3f} m"
        elif h < -limits.max_rebound_m or h - self.lowest > limits.max_rebound_m:
            self.inhibit = "rebound or invalid local height"
        elif self.offboard_disarm and not 0 <= h <= self.cfg.disarm_height_m:
            self.inhibit = "height outside ground disarm window"
        elif self.phase == "DELAY" and h > limits.landed_max_height_m:
            self.inhibit = "height inconsistent with touchdown"
        elif tilt > math.radians(self.cfg.approach.max_tilt_deg):
            self.inhibit = "excessive landing tilt"

    def velocity(self, speed, stamp, ros, now):
        if math.isfinite(speed) and speed >= 0 and self._sample("velocity", stamp, ros, now, 0.5):
            self.speed = speed

    def observation(self, station, camera_ready, fix, stamp, ros, now, reason=""):
        # No post-lock observations can alter the target or the descent state.
        if self.phase not in ("WAIT", "VISUAL", "COARSE"):
            return
        valid = (station == self.cfg.station and camera_ready
                 and self._sample("image", stamp, ros, now, self.cfg.approach.observation_max_age_s))
        self.camera_ready = valid
        if self.phase == "WAIT":
            if station != self.cfg.station:
                self.camera_issue = f"站号不符，收到 {station}，期望 {self.cfg.station}"
            elif not camera_ready:
                self.camera_issue = "相机未就绪 " + (reason or "检查图像、标定和 map 位姿")
            else:
                self.camera_issue = "图像时间戳过期或未更新"
        if fix is not None and fix.stamp != stamp:
            valid = False
        if self.phase in ("VISUAL", "COARSE"):
            self.pending = fix if valid else None
            if self.pending is None or self.pending.mask == 15:
                self.guide.hints.clear()

    def switch_response(self, phase, ok, now):
        if self.phase == phase and self.phase in SWITCH:
            if not ok or now - self.switch_at >= 1.0:
                self.fail("control handover rejected or unconfirmed")
            else:
                self.switched = True

    def land_response(self, ok, now):
        if self.phase == "LANDING":
            if not ok or now - self.land_at >= min(2.0, self.route.landing):
                self.fail("ground disarm RPC rejected or unconfirmed" if self.offboard_disarm
                          else "landing RPC rejected or unconfirmed")
            else:
                self.land_accepted = True

    def ack(self, value, now):
        if self.phase == "ACK" and value == self.release_id:
            if 0 <= now - self.release_at < self.cfg.release.ack_timeout_s:
                self.phase, self.reason = "COMPLETE", "servo write acknowledged"
            else:
                self.fail("late servo ACK, result unknown")

    def _send(self, wp, frame, label, now, ros_ns):
        if self.goal and ros_ns <= self.goal.stamp_ns:
            self.fail("goal clock did not advance")
            return
        self.goal = Goal(ros_ns, frame, wp, label)
        self.sent, self.retries = now, 0
        self.accepted = self.reached = self.arrived = False
        self.pending = None
        return Command("POSE", self.goal)

    def _route_goal(self, now, ros_ns):
        label = "waypoint %d/%d" % (self.index+1, len(self.route.waypoints))
        return self._send(self.route.waypoints[self.index], self.route.frame, label, now, ros_ns)

    def _land(self, now, ros, emergency=False):
        self.emergency = emergency
        if not emergency:
            self.lowest = self.decision.height
        self.phase, self.land_at, self.land_ros = "LANDING", now, ros
        return Command("LAND")

    def _flight(self, now, ros_ns, ros):
        if not (self.armed and self.mode == "OFFBOARD" and (self.ready or self.phase in SWITCH)
                and self._fresh("pose", now, ros, 0.5) and self._fresh("velocity", now, ros, 0.5)):
            return self.fail("control or navigation unavailable")
        if self.touchdown_at is not None:
            if now - self.touchdown_at >= self.route.landing:
                return self.fail("OFFBOARD touchdown timeout")
        elif self.guide:
            reason = self.guide.check_timeout(now)
            if reason:
                return self.fail(reason)
        if self.phase in SWITCH:
            return self._handover(now, ros_ns, ros)
        if self.phase in STREAM:
            return self._track(now, ros_ns, ros)
        elapsed = now - self.sent
        if not self.accepted:
            if elapsed >= min(2.0, self.route.waypoint):
                return self.fail("missing goal acceptance")
            if (self.ctrl == "HOVER" and self.retries < 2
                    and 0.30 * (self.retries + 1) <= elapsed < 0.9):
                self.retries += 1
                return Command("POSE", self.goal)
        settled = (self.accepted and self.reached and self.arrived and self.ctrl == "POSE_CTRL"
                   and self.times.get("arrived", -INF) >= self.accepted_at
                   and now - self.times.get("arrived", -INF) < 0.5)
        nav = Nav(*self.pose, self.speed)
        if self.phase == "ROUTE":
            if elapsed >= self.route.waypoint:
                if self.cfg.autoland and self.accepted and self.ctrl == "POSE_CTRL":
                    return self._land(now, ros, emergency=True)
                return self.fail("waypoint timeout" if self.cfg.autoland else
                                 "waypoint timeout, autoland disabled, no landing target")
            if settled:
                if self.index + 1 < len(self.route.waypoints):
                    self.index += 1
                    return self._route_goal(now, ros_ns)
                # Discard every observation acquired before the final settled receipt.
                self.phase = "VISUAL"
                self.guide = Guidance(self.cfg.approach, nav, ros, now)
                self.pending = None
        if self.phase == "VISUAL":
            fix, self.pending = self.pending, None
            stable = settled and self.landed_state == AIR and self.speed <= self.cfg.approach.max_speed_mps
            decision = self.guide.seek(fix, nav, stable, ros, now)
            if decision:
                if decision.action == "ACQUIRED":
                    self.decision = decision
                self.pause_from = self.ctrl
                self.phase, self.switch_at, self.switched = "PAUSING", now, False
                return Command("HOVER")
        if now - self.heartbeat_at >= 0.09:
            self.heartbeat_at = now
            return Command("HEARTBEAT", self.goal.stamp_ns)

    def _handover(self, now, ros_ns, ros):
        # Only resume the pause explicitly requested and acknowledged by this task.
        if now - self.switch_at >= 1.0 or self.landed_state != AIR:
            return self.fail("control handover timeout or not airborne")
        if not self.switched or min(self.times[k] for k in ("state", "ready")) < self.switch_at:
            return
        if self.phase == "PAUSING" and self.ctrl == "PAUSED" and not self.ready:
            self.phase, self.switch_at, self.switched = "RESUMING", now, False
            return Command("RESUME")
        if self.phase == "RESUMING" and self.ctrl == "HOVER" and self.ready:
            self.phase = "TOUCHDOWN" if self.touchdown_at is not None else (
                "TRACK" if self.guide.lock else "COARSE")
            self.switch_at, self.stream_owned, self.stream_at = now, False, -INF
            self.guide.hints.clear()
            self.guide.last_sample = ros
            self.pending = None
            return self._track(now, ros_ns, ros)

    def _track(self, now, ros_ns, ros):
        if self.phase != "TOUCHDOWN" and self.landed_state != AIR:
            return self.fail("airborne state lost during approach")
        if not self.stream_owned and now - self.switch_at >= 0.75:
            return self.fail("controller did not accept " + STREAM[self.phase])
        nav = Nav(*self.pose, self.speed)
        fresh = all(self._fresh(k, now, ros, 0.25) for k in ("pose", "velocity"))
        if self.phase == "TOUCHDOWN":
            return self._touchdown(nav, fresh, now, ros_ns, ros)
        if self.phase == "COARSE":
            kind, payload = "VELOCITY", STOP
            if self.stream_owned:
                fix, self.pending = self.pending, None
                self.decision = self.guide.seek(fix, nav, fresh, ros, now)
                if self.guide.lock:
                    # Explicitly cancel velocity control before opening a position stream.
                    self.pause_from = self.ctrl
                    self.phase, self.switch_at, self.switched = "PAUSING", now, False
                    return Command("HOVER")
                if self.decision:
                    payload = self.decision.velocity
        else:
            kind = "REFERENCE"
            if not self.stream_owned:
                if not fresh or not self.guide.safe_to_start(nav):
                    return self.fail("invalid navigation at position handover")
                payload = self.guide.start_reference(nav, self.stamps["pose"])
            else:
                self.decision = self.guide.track(nav, self.stamps["pose"], fresh=fresh)
                if self.decision.action == "LAND":
                    if self.cfg.autoland:
                        return self._land(now, ros)
                    # The same stable handoff gate applies to both routes. Base
                    # requires an explicit pause/resume to leave POSE_REF.
                    self.lowest = self.decision.height
                    self.touchdown_at = now
                    self.pause_from = self.ctrl
                    self.phase, self.switch_at, self.switched = "PAUSING", now, False
                    self.decision = None
                    return Command("HOVER")
                payload = self.decision.reference
        return self._stream(kind, payload, now, ros_ns)

    def _stream(self, kind, payload, now, ros_ns):
        if now - self.stream_at >= 0.045 and ros_ns > self.stream_stamp:
            self.stream_at, self.stream_stamp = now, ros_ns
            return Command(kind, (ros_ns, payload))

    def disarm_allowed(self, now, ros):
        """Recheck when dispatching the single, non-forced MAVROS disarm."""
        p = self.cfg.approach
        if (self.cfg.autoland or self.phase not in ("TOUCHDOWN", "LANDING")
                or not self.guide or not self.guide.lock or self.descent_ros is None
                or not self.connected or not self.armed or self.mode != "OFFBOARD"
                or self.ctrl != "VEL_CTRL" or not self.stream_owned or not self.ready
                or self.landed_state != GROUND or self.stamps["ground"] <= self.descent_ros
                or self.inhibit or self.speed > p.track_max_speed_mps
                or not all(self._fresh(k, now, ros, t) for k, t in (
                    ("pose", .25), ("velocity", .25), ("ground", 1.25), ("fcu", 2.5)))
                or now - min(self.times["state"], self.times["ready"]) >= .5):
            return False
        # final_xy_tolerance_m gates the start of the final descent. Once
        # grounded, do not wait for airborne alignment again. _check_landing
        # still latches excursions beyond the pusher's actual capture radius.
        height = self.pose[2] - self.guide.lock.center[2]
        return 0 <= height <= self.cfg.disarm_height_m and self.pose[4] <= math.radians(p.max_tilt_deg)

    def _touchdown(self, nav, fresh, now, ros_ns, ros):
        if not fresh or self.inhibit:
            return self.fail(self.inhibit or "stale navigation during OFFBOARD touchdown")
        self.decision = self.guide.touchdown(nav)
        if self.decision.height < 0:
            return self.fail("below locked board plane without touchdown")
        if self.landed_state == GROUND:
            if not self.disarm_allowed(now, ros):
                return self.fail(f"ground report outside disarm interlocks: height={self.decision.height:.3f} "
                                 f"limit={self.cfg.disarm_height_m:.3f} xy={self.decision.error:.3f} "
                                 f"speed={self.speed:.3f}")
            self.offboard_disarm = True
            self.phase, self.land_at, self.land_ros = "LANDING", now, ros
            return Command("DISARM")
        if self.landed_state != AIR:
            return self.fail("unknown ground state during OFFBOARD touchdown")
        payload = self.decision.velocity if self.stream_owned else STOP
        command = self._stream("VELOCITY", payload, now, ros_ns)
        if command and payload[2] < 0 and self.descent_ros is None:
            self.descent_ros = ros
        return command

    def brake_on_failure(self, now, ros_ns):
        """Cancel a still-live descent instead of waiting for the base velocity watchdog."""
        if (self.phase == "FAILED" and self.descent_ros is not None and self.stream_owned
                and self.ctrl == "VEL_CTRL" and self.ready and self.connected and self.armed
                and self.mode == "OFFBOARD" and ros_ns > self.stream_stamp
                and self._fresh("fcu", now, ros_ns * 1e-9, 2.5)
                and now - min(self.times["state"], self.times["ready"]) < .5):
            return Command("VELOCITY", (ros_ns, STOP))

    def _landing(self, now, servo_ready):
        if now - self.land_at >= self.route.landing:
            return self.fail("landing timeout")
        if not self.land_accepted:
            if now - self.land_at >= 2.0:
                self.fail("landing RPC timeout")
            return
        if self.ctrl != self.terminal_state:
            return
        if self.emergency:
            return self.fail("waypoint timeout, contingency landing confirmed")
        if (self.disarmed and not self.armed and self.landed_state == GROUND
                and self.stamps["ground"] > self.land_ros and self.times["state"] >= self.land_at):
            if self.inhibit:
                return self.fail(self.inhibit)
            if self.stamps.get("pose", -INF) <= self.land_ros:
                return
            if self.pose[2] - self.guide.lock.center[2] > self.cfg.release.landed_max_height_m:
                return self.fail("height inconsistent with touchdown")
            if not self.cfg.release_enabled:
                self.phase, self.reason = "COMPLETE", "已着地并锁桨，投放已禁用"
                return
            if not servo_ready:
                return self.fail("no servo/ACK link at touchdown")
            self.phase, self.delay_at = "DELAY", now

    def _startup_blockers(self, now, ros, flight_links, servo_ready, *, standby=False):
        """Keep the actual WAIT gate and its diagnostics in one place."""
        if ros <= 0:
            yield "ROS 时钟"
        if not flight_links:
            yield "控制器指令或航点回执连接"
        if self.cfg.release_enabled and not servo_ready:
            yield "舵机命令接收端或唯一 ACK 发布端"
        if not self.connected or not self._fresh("fcu", now, ros, 2.5):
            yield "飞控连接或 /mavros/state 更新"
        elif not standby:
            if not self.armed:
                yield "飞控未解锁"
            if self.mode != "OFFBOARD":
                yield "飞控模式 " + (self.mode or "未知") + "，等待 OFFBOARD"
        if not self._fresh("ground", now, ros, 2.5) or self.landed_state not in (GROUND, AIR):
            yield "着陆状态 /mavros/extended_state"
        if now - self.times.get("state", -INF) >= 1.0:
            yield "控制器状态 /uav_ctrl/state"
        elif self.ctrl != ("WAIT_OFFBOARD" if standby else "HOVER"):
            yield "控制器 " + self.ctrl + "，等待 HOVER"
        if now - self.times.get("ready", -INF) >= 1.0 or (not standby and not self.ready):
            yield "控制器 /uav_ctrl/ready"
        if not self._fresh("pose", now, ros, 0.5):
            yield "map 位姿 /mavros/local_position/pose"
        if not self._fresh("velocity", now, ros, 0.5):
            yield "速度 /mavros/local_position/velocity_local"
        if not self.camera_ready or not self._fresh("image", now, ros, self.cfg.approach.observation_max_age_s):
            yield self.camera_issue

    def tick(self, now, ros_ns, flight_links=True, servo_ready=True):
        """Return at most one command. The adapter publishes it under the same lock."""
        if self.done:
            return
        if self.phase == "ACK":
            if now - self.release_at >= self.cfg.release.ack_timeout_s:
                self.fail("servo ACK timeout, result unknown, no retry")
            return
        ros = ros_ns * 1e-9
        if ros < getattr(self, "_last_ros", 0):
            return self.fail("ROS clock moved backwards")
        self._last_ros = ros
        if self.phase == "WAIT":
            if self.manual_start:
                # Require a healthy, disarmed ground observation before accepting
                # the pilot transition. Human preparation time is not a sensor timeout.
                if self.armed:
                    if not self.waiting_for_pilot:
                        return self.fail("系统就绪前飞控已解锁，拒绝接管")
                    self.manual_start = self.waiting_for_pilot = False
                elif not self.connected or not self._fresh("fcu", now, ros, 2.5):
                    self.waiting_for_pilot = False
                elif (self.landed_state == GROUND and self.mode not in ("", "OFFBOARD")
                      and not any(self._startup_blockers(now, ros, flight_links, servo_ready, standby=True))):
                    # HOVER and the armed heartbeat travel on independent topics.
                    # Remember the prior ground check across that transition,
                    # but still require every live input before the first goal.
                    self.waiting_for_pilot = True
                    self.start = now
            self.wait_reasons = tuple(self._startup_blockers(now, ros, flight_links, servo_ready))
            if now - self.start >= self.route.startup:
                return self.fail("startup timeout " + "、".join(self.wait_reasons))
            if not self.wait_reasons:
                self.phase = "ROUTE"
                return self._route_goal(now, ros_ns)
            return
        status = now - min(self.times.get(k, -INF) for k in ("ready", "state")) < 1.0
        telemetry = (self.connected and self._fresh("fcu", now, ros, 2.5)
                     and self._fresh("ground", now, ros, 2.5))
        if not status or not telemetry:
            return self.fail("stale controller or FCU telemetry")
        if self.phase in FLIGHT:
            if not flight_links:
                return self.fail("lost controller connection")
            return self._flight(now, ros_ns, ros)
        if not self.emergency and not self._fresh("pose", now, ros, 0.5):
            self.inhibit = "landing pose unavailable"
        if self.phase == "LANDING":
            self._landing(now, servo_ready)
            if (self.offboard_disarm and self.phase == "LANDING" and self.armed
                    and self.ctrl == "VEL_CTRL" and self.ready):
                # FCU status can lag the command ACK. Never repeat DISARM.
                return self._stream("VELOCITY", STOP, now, ros_ns)
            return
        if self.phase == "DELAY":
            if self.inhibit:
                return self.fail(self.inhibit)
            if self.armed or self.ctrl != self.terminal_state or self.landed_state != GROUND or not servo_ready:
                return self.fail("lost interlock during pusher delay")
            deadline = self.delay_at + self.cfg.release.post_disarm_delay_s
            # Require post-delay updates, not only cached pre-delay status.
            if min(self.times[k] for k in ("state", "fcu", "ground", "pose")) >= deadline:
                self.phase, self.release_at = "ACK", now
                return Command("RELEASE", [self.release_id] + self.cfg.release.angles_deg)
