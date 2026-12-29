import math
from dataclasses import replace
from pathlib import Path
import unittest

from inlet_mission.guidance import Fix, Guidance, Nav
from inlet_mission.mission import Mission, GROUND, AIR
from inlet_mission.settings import Settings, Route

CFG = Settings.load(Path(__file__).resolve().parents[1] / "src/inlet_mission/config/mission.yaml")


class Rig:
    """Fake two independent clocks, controller receipts, FCU, camera and serial link."""
    def __init__(self, cfg=CFG, count=1, servo=True):
        self.t = 10.
        self.servo = servo
        self.ctrl, self.armed, self.ground = "HOVER", True, AIR
        self.pose = (0., 0., 0.62, 0., 0.)
        self.center = (0., 0., 0.)
        self.framing_xy = ()
        self.mask = 15
        self.cmds = []
        route = Route([(0., 0., 0.62, None)]*count, "map", 5., 10., 20.)
        self.m = Mission(route, cfg, self.t, 54321)

    def step(self, dt=0.1, *, accepted=True, reached=True, arrived=True, camera=True, skip=(),
             links=True, servo=None, speed=0., clock=None):
        self.t = round(self.t + dt, 6)
        now, ros = self.t, self.t + 100 if clock is None else clock
        m = self.m
        if self.ctrl == "AUTO":
            self.ctrl = "POSE_CTRL"
        flight = self.ctrl in ("HOVER", "POSE_CTRL", "VEL_CTRL")
        if "ctrl" not in skip:
            m.controller("state", self.ctrl, now)
            m.controller("ready", flight, now)
        if "fcu" not in skip:
            m.fcu(True, self.armed, "OFFBOARD" if flight or self.ctrl == "PAUSED" else "AUTO.LAND",
                  ros, ros, now)
        if "ground" not in skip:
            m.ground(self.ground, ros, ros, now)
        if "pose" not in skip:
            pose = self.pose if self.armed else (*self.pose[:2], 0.055, *self.pose[3:])
            m.position(pose, ros, ros, now)
        if "speed" not in skip:
            m.velocity(speed, ros, ros, now)
        if self.ctrl == "POSE_CTRL" and m.goal:
            if accepted:
                m.receipt("accepted", m.goal.stamp_ns, now)
            if reached:
                m.receipt("reached", m.goal.stamp_ns, now)
            m.controller("arrived", arrived, now)
        if camera:
            fix = Fix(ros, self.center, 0., self.mask, self.framing_xy) if self.mask else None
            m.observation("FI01", True, fix, ros, ros, now)
        cmd = m.tick(now, round(ros*1e9), links, self.servo if servo is None else servo)
        if cmd:
            self.cmds.append(cmd.kind)
            if cmd.kind == "POSE":
                self.ctrl = "AUTO"
            elif cmd.kind in ("HOVER", "RESUME"):
                self.ctrl = "PAUSED" if cmd.kind == "HOVER" else "HOVER"
                m.switch_response(m.phase, True, now)
            elif cmd.kind == "VELOCITY":
                self.ctrl = "VEL_CTRL"
            elif cmd.kind == "LAND":
                self.ctrl = "LANDING"
        return cmd

    def to_visual(self):
        for _ in range(10):
            self.step()
            if self.m.phase == "VISUAL":
                return
        raise AssertionError(self.m.reason)

    def to_request(self):
        self.to_visual()
        for _ in range(30):
            self.step()
            if self.m.phase == "LANDING":
                return
        raise AssertionError((self.m.phase, self.m.reason))

    def to_track(self):
        self.pose = (0., 0., 1., 0., 0.)
        self.to_visual()
        for _ in range(25):
            self.step()
            if self.m.phase == "TRACK" and self.m.velocity_owned:
                return
        raise AssertionError((self.m.phase, self.m.reason))

    def to_delay(self):
        self.to_request()
        self.m.land_response(True, self.t+0.05)
        self.step()
        self.armed, self.ctrl, self.ground = False, "LANDED", GROUND
        self.step(camera=False)
        if self.m.phase != "DELAY":
            raise AssertionError(self.m.reason)

    def to_release(self):
        self.to_delay()
        for _ in range(70):
            result = self.step(camera=False)
            if result and result.kind == "RELEASE":
                return result
        raise AssertionError(self.m.reason)


class TestMission(unittest.TestCase):
    def test_landing_only_never_commands_a_servo_even_if_present(self):
        for connected in (False, True):
            with self.subTest(connected=connected):
                r = Rig(replace(CFG, release_enabled=False), count=3, servo=connected)
                r.to_request()
                self.assertEqual(r.cmds.count("POSE"), 3)
                self.assertIn("VELOCITY", r.cmds)
                r.m.land_response(True, r.t)
                r.ctrl = "LANDED"
                r.pose = (0., 0., 0.05, 0., 0.)
                r.ground = GROUND
                r.step()
                self.assertEqual(r.m.phase, "LANDING")  # still armed
                r.armed, r.ground = False, AIR
                r.step()
                self.assertEqual(r.m.phase, "LANDING")  # no ground confirmation
                r.ground = GROUND
                self.assertIsNone(r.step())
                self.assertEqual(r.m.phase, "COMPLETE")
                self.assertIsNone(r.m.delay_at)
                self.assertIsNone(r.m.release_at)
                for _ in range(70):
                    r.step()
                self.assertEqual(r.cmds.count("LAND"), 1)
                self.assertNotIn("RELEASE", r.cmds)

    def test_landing_only_keeps_landing_interlocks(self):
        for fault in ("no_response", "unsafe_height", "takeover", "stale_pose", "rearmed"):
            with self.subTest(fault=fault):
                r = Rig(replace(CFG, release_enabled=False), servo=False)
                r.to_request()
                if fault != "no_response":
                    r.m.land_response(True, r.t)
                if fault == "unsafe_height":
                    r.pose = (0., 0., 0.5, 0., 0.)
                    r.step()
                if fault == "stale_pose":
                    r.step(dt=0.6, skip=("pose",))
                if fault == "rearmed":
                    r.armed = False
                    r.step()
                    r.armed = True
                    r.step()
                r.armed, r.ground = False, GROUND
                r.ctrl = "RELEASED" if fault == "takeover" else "LANDED"
                if fault == "unsafe_height":
                    r.step(skip=("pose",))
                    self.assertIn("height inconsistent", r.m.reason)
                for _ in range(23):
                    r.step()
                self.assertEqual(r.m.phase, "FAILED")
                self.assertNotIn("RELEASE", r.cmds)

    def test_landing_only_requires_pose_from_this_landing(self):
        r = Rig(replace(CFG, release_enabled=False), servo=False)
        r.to_request()
        r.m.land_response(True, r.t)
        r.armed, r.ground, r.ctrl = False, GROUND, "LANDED"
        r.step(skip=("pose",))
        self.assertEqual(r.m.phase, "LANDING")
        r.step()
        self.assertEqual(r.m.phase, "COMPLETE")
        self.assertNotIn("RELEASE", r.cmds)

    def test_wait_reports_actual_missing_inputs(self):
        r = Rig(servo=False)
        r.step()
        self.assertEqual(len(r.m.wait_reasons), 1)
        self.assertIn("ACK", r.m.wait_reasons[0])
        r.step(dt=5.)
        self.assertEqual(r.m.phase, "FAILED")
        self.assertIn("ACK", r.m.reason)
        for missing, detail in (("pose", "map"), ("speed", "velocity_local"), ("ground", "extended_state"),
                                ("fcu", "/mavros/state"), ("ctrl", "ready"), ("camera", "observation"),
                                ("links", "回执")):
            with self.subTest(missing=missing):
                r = Rig(replace(CFG, release_enabled=False), servo=False)
                self.assertIsNone(r.step(skip=(missing,), camera=missing != "camera", links=missing != "links"))
                self.assertEqual(r.m.phase, "WAIT")
                self.assertIn(detail, str(r.m.wait_reasons))
                self.assertNotIn("舵机", str(r.m.wait_reasons))
                self.assertEqual(r.step().kind, "POSE")
                self.assertFalse(r.m.wait_reasons)

    def test_wait_reports_vision_and_mode_without_requiring_qr_at_takeoff(self):
        r = Rig(replace(CFG, release_enabled=False), servo=False)
        r.ctrl, r.armed = "WAIT_OFFBOARD", False
        r.m.observation("FI02", True, None, 110., 110., 10.)
        r.step(camera=False)
        self.assertIn("站号", str(r.m.wait_reasons))
        self.assertIn("未解锁", str(r.m.wait_reasons))
        self.assertIn("OFFBOARD", str(r.m.wait_reasons))
        r.m.observation("FI01", False, None, 110.1, 110.1, 10.1, reason="no synchronized map pose")
        r.step(camera=False)
        self.assertIn("no synchronized map pose", str(r.m.wait_reasons))
        r.ctrl, r.armed, r.mask = "HOVER", True, 0
        self.assertEqual(r.step().kind, "POSE")

    def test_startup_waits_for_landing_sensor_and_links(self):
        for missing in ("ground", "camera", "controller", "servo"):
            with self.subTest(missing=missing):
                r = Rig()
                if missing == "ground":
                    r.ground = 0
                for _ in range(12):
                    r.step(camera=missing != "camera", links=missing != "controller",
                           servo=missing != "servo")
                self.assertEqual(r.m.phase, "WAIT")
                self.assertEqual(r.cmds, [])
                r.ground = GROUND
                self.assertEqual(r.step().kind, "POSE")

    def test_wait_for_fresh_pose_after_delay(self):
        r = Rig()
        r.to_delay()
        for _ in range(49):
            self.assertIsNone(r.step(camera=False))
        self.assertIsNone(r.step(skip=("pose",), camera=False))
        self.assertEqual(r.m.phase, "DELAY")
        self.assertEqual(r.step(camera=False).kind, "RELEASE")

    def test_last_point_and_settle_gate(self):
        r = Rig(count=5)
        for n in range(5):
            goal = r.step()
            self.assertEqual(goal.kind, "POSE")
            self.assertEqual(r.m.index, n)
            for _ in range(10):
                r.step(reached=False, arrived=True)
                self.assertEqual(r.m.phase, "ROUTE")
            r.step(reached=True, arrived=False)
            self.assertEqual(r.m.phase, "ROUTE")
        r.step()
        self.assertEqual(r.m.phase, "VISUAL")
        self.assertEqual(len(r.m.guide.samples), 0)
        self.assertEqual(r.cmds.count("POSE"), 5)
        self.assertNotIn("LAND", r.cmds)
        self.assertTrue(r.cmds.count("HEARTBEAT") >= 50)

    def test_release_uses_confirmations_and_one_id(self):
        r = Rig()
        r.to_request()
        r.m.ack(54321, r.t)
        r.m.land_response(True, r.t+0.05)
        for _ in range(55):
            r.step()
        self.assertEqual(r.m.phase, "LANDING")
        r.armed, r.ctrl = False, "LANDED"
        for _ in range(10):
            r.step(camera=False)
        self.assertEqual(r.m.phase, "LANDING")
        r.ground = GROUND
        r.step()
        self.assertEqual(r.m.delay_at, r.t)
        for _ in range(49):
            self.assertIsNone(r.step())
        r.step(skip=("fcu",))
        self.assertEqual(r.m.phase, "DELAY")
        release = r.step()
        self.assertEqual(release.data, [54321, 145, 90, 90])
        self.assertGreaterEqual(r.t - r.m.delay_at, 5.)
        r.m.ack(32, r.t)
        r.step()
        self.assertEqual(r.m.phase, "ACK")
        r.m.ack(54321, r.t)
        self.assertEqual(r.m.phase, "COMPLETE")
        for _ in range(30):
            r.step()
        self.assertEqual(r.cmds.count("RELEASE"), 1)

    def test_six_channels_and_configurable_wait(self):
        cfg = replace(CFG, release=replace(CFG.release, post_disarm_delay_s=1.2,
                                          angles_deg=[135, 90, 90, 90, 90, 80]))
        r = Rig(cfg)
        self.assertEqual(r.to_release().data, [54321, 135, 90, 90, 90, 90, 80])
        self.assertAlmostEqual(r.m.release_at - r.m.delay_at, 1.2)

    def test_ack_timeout_no_retry(self):
        r = Rig()
        r.to_release()
        for _ in range(25):
            r.step()
        r.m.ack(54321, r.t)
        self.assertEqual(r.m.phase, "FAILED")
        self.assertEqual(r.cmds.count("RELEASE"), 1)

    def test_cancel_reject_takeover_and_old_receipts(self):
        for reason in ("cancelled", "rejected", "RELEASED", "LINK_LOST", "PAUSED",
                       "DISARMED", "LAND_FAILED", "LANDING", "LANDED", "VEL_CTRL"):
            with self.subTest(reason=reason):
                r = Rig()
                cmd = r.step()
                r.m.receipt("reached", cmd.data.stamp_ns - 1, r.t)
                r.step(reached=False)
                self.assertFalse(r.m.reached)
                if reason.islower():
                    r.m.receipt(reason, cmd.data.stamp_ns, r.t)
                else:
                    r.m.controller("state", reason, r.t)
                self.assertEqual(r.m.phase, "FAILED")
                self.assertIsNone(r.step())
                self.assertNotIn("LAND", r.cmds)

    def test_missing_goal_or_unconfirmed_land(self):
        for problem in ("no_accept", "lost_response", "rejected", "not_landed"):
            with self.subTest(problem=problem):
                r = Rig()
                if problem == "no_accept":
                    r.step()
                    for _ in range(24):
                        r.step(accepted=False)
                else:
                    r.to_request()
                    if problem != "lost_response":
                        r.m.land_response(problem != "rejected", r.t)
                    for _ in range(205):
                        r.step()
                self.assertEqual(r.m.phase, "FAILED")
                self.assertNotIn("RELEASE", r.cmds)

    def test_accepted_route_timeout_lands_without_release(self):
        r = Rig()
        r.step()
        for _ in range(102):
            r.step(reached=False)
        self.assertTrue(r.m.emergency)
        r.m.land_response(True, r.t)
        r.armed, r.ctrl, r.ground = False, "LANDED", GROUND
        r.step()
        self.assertEqual(r.m.phase, "FAILED")
        self.assertNotIn("RELEASE", r.cmds)

    def test_handover_requires_ack_and_expected_state(self):
        for phase in ("PAUSING", "RESUMING"):
            for case in ("no_ack", "wrong_state", "rejected"):
                with self.subTest(phase=phase, case=case):
                    r = Rig()
                    for _ in range(15):
                        r.step()
                        if r.m.phase == phase:
                            break
                    self.assertEqual(r.m.phase, phase)
                    if case == "no_ack":
                        r.m.switched = False
                    if case == "wrong_state":
                        r.ctrl = "VEL_CTRL"
                    if case == "rejected":
                        r.m.switch_response(phase, False, r.t)
                    for _ in range(12):
                        r.step()
                    self.assertEqual(r.m.phase, "FAILED")
                    self.assertNotIn("VELOCITY", r.cmds)
                    self.assertNotIn("LAND", r.cmds)

    def test_short_miss_does_not_reset_descent_but_loss_stops_and_fails(self):
        r = Rig()
        r.pose = (0., 0., 1., 0., 0.)
        for _ in range(30):
            cmd = r.step()
            if cmd and cmd.kind == "VELOCITY" and cmd.data[1][2] < 0:
                break
        self.assertLess(cmd.data[1][2], 0.)
        r.mask = 3
        self.assertLess(r.step().data[1][2], 0.)  # recent good review is still fresh
        r.mask = 15
        self.assertLess(r.step().data[1][2], 0.)
        for _ in range(3):
            self.assertLess(r.step(camera=False).data[1][2], 0.)
        self.assertEqual(r.step(camera=False).data[1], (0., 0., 0., 0.))
        self.assertEqual(r.m.decision.action, "HOLD")
        for _ in range(36):
            r.step(camera=False)
        self.assertEqual(r.m.phase, "FAILED")
        self.assertEqual(r.m.reason, "visual target lost")
        self.assertEqual(r.cmds.count("RESUME"), 1)
        self.assertNotIn("LAND", r.cmds)

    def test_interleaved_misses_and_three_code_reviews_during_motion(self):
        # Integrate commanded velocities at 20 Hz. Every 12th image is unusable,
        # so a controller requiring 0.65 s of uninterrupted images cannot descend.
        r = Rig(replace(CFG, release_enabled=False), count=3, servo=False)
        r.pose = (1.5, 2., 1., 0., 0.)
        r.center = (1.54, 1.97, -.16)
        r.to_visual()
        lock = None
        speed = 0.
        actions = []
        for k in range(300):
            r.mask = 0 if k % 12 == 0 else (13 if lock else 15)
            cmd = r.step(dt=.05, speed=speed)
            if r.m.phase == "LANDING":
                break
            if r.m.phase != "TRACK":
                continue
            if lock is None:
                lock = r.m.guide.lock
            self.assertIs(r.m.guide.lock, lock)
            actions.append(r.m.decision.action)
            if cmd and cmd.kind == "VELOCITY":
                v = cmd.data[1]
                speed = math.hypot(*v[:3])
                r.pose = tuple(x+.05*dx for x, dx in zip(r.pose[:4], v)) + (0.,)
        self.assertEqual(r.m.phase, "LANDING", r.m.reason)
        self.assertEqual(r.cmds.count("POSE"), 3)
        self.assertEqual(r.cmds.count("LAND"), 1)
        self.assertNotIn("HOLD", actions)
        self.assertNotIn("ALIGN", actions[actions.index("DESCEND"):])
        self.assertLess(r.m.decision.error, CFG.approach.final_xy_tolerance_m)
        self.assertNotIn("RELEASE", r.cmds)

    def test_pair_or_triple_only_frames_view_until_an_independent_four_code_lock(self):
        for mask in (3, 5, 12, 13):
            with self.subTest(mask=mask):
                r = Rig(count=3)
                r.pose = (0., 0., 1., 0., 0.)
                r.center = (.19, -.04, 0.)
                r.framing_xy = (.10, -.04)
                r.mask = mask
                r.to_visual()
                self.assertEqual(r.cmds.count("POSE"), 3)
                self.assertNotIn("VELOCITY", r.cmds)
                for _ in range(12):
                    command = r.step()
                    if command and command.kind == "VELOCITY" and command.data[1][0] > 0:
                        break
                self.assertEqual(r.m.phase, "COARSE")
                vx, vy, vz, yaw_rate = command.data[1]
                self.assertGreater(vx, 0.)
                self.assertLess(vy, 0.)
                self.assertAlmostEqual(vx / vy, -.10/.04)
                self.assertLessEqual(math.hypot(vx, vy), .060001)
                self.assertEqual((vz, yaw_rate), (0., 0.))
                self.assertIsNone(r.m.guide.lock)
                r.mask = 0
                self.assertEqual(r.step().data[1], (0., 0., 0., 0.))
                r.mask = 15
                r.center = (.17, -.02, .01)
                for _ in range(6):
                    self.assertEqual(r.step().data[1], (0., 0., 0., 0.))
                    self.assertIsNone(r.m.guide.lock)
                for _ in range(4):
                    r.step()
                    if r.m.phase == "TRACK":
                        break
                self.assertEqual(r.m.phase, "TRACK")
                self.assertEqual(r.m.guide.lock.mask, 15)
                self.assertTrue(all(f.mask == 15 for f in r.m.guide.samples))
                self.assertAlmostEqual(r.m.guide.lock.center[0], .17)
                self.assertEqual(r.cmds.count("HOVER"), 1)
                self.assertEqual(r.cmds.count("RESUME"), 1)
                self.assertNotIn("LAND", r.cmds)

    def test_partial_estimates_never_trigger_descent_even_at_handoff_height(self):
        r = Rig()
        r.mask = 6
        r.framing_xy = (-.09, .02)
        r.to_visual()
        for _ in range(115):
            cmd = r.step()
            if cmd and cmd.kind == "VELOCITY":
                self.assertEqual(cmd.data[1][2:], (0., 0.))
        self.assertIn("coarse alignment timeout", r.m.reason)
        self.assertIsNone(r.m.guide.lock)
        self.assertNotIn("LAND", r.cmds)
        self.assertNotIn("RELEASE", r.cmds)

    def test_unsafe_or_inconsistent_hints_cannot_take_control(self):
        for fault in ("single", "nan", "far", "vary", "wrong_height", "missing"):
            with self.subTest(fault=fault):
                r = Rig()
                r.mask = 1 if fault == "single" else 6
                r.center = (.5 if fault == "far" else .14, 0., .48 if fault == "wrong_height" else 0.)
                r.framing_xy = (.05, .01)
                if fault == "nan":
                    r.framing_xy = (.2, math.nan)
                r.to_visual()
                for i in range(16):
                    if fault == "vary":
                        r.framing_xy = (.1 if i % 2 else -.1, .01)
                    r.step(camera=fault != "missing" or i == 0)
                self.assertEqual(r.m.phase, "VISUAL")
                self.assertNotIn("HOVER", r.cmds)
                self.assertNotIn("VELOCITY", r.cmds)

    def test_map_jump_or_lost_navigation_ends_tracking(self):
        for fault in ("xy", "z", "yaw", "pose", "speed"):
            with self.subTest(fault=fault):
                r = Rig()
                r.to_track()
                if fault in ("pose", "speed"):
                    for _ in range(3):
                        cmd = r.step(skip=(fault,))
                    self.assertEqual(cmd.data[1], (0., 0., 0., 0.))
                    for _ in range(4):
                        r.step(skip=(fault,))
                    self.assertIn("navigation", r.m.reason)
                else:
                    pose = list(r.pose)
                    pose[{"xy": 0, "z": 2, "yaw": 3}[fault]] += .25
                    r.pose = tuple(pose)
                    r.step()
                    self.assertIn("map pose jump", r.m.reason)
                    self.assertIsNone(r.m.guide.lock)
                self.assertEqual(r.m.phase, "FAILED")
                self.assertNotIn("LAND", r.cmds)
                self.assertNotIn("RELEASE", r.cmds)

    def test_conflict_before_next_tick_cannot_be_hidden_by_one_good_frame(self):
        r = Rig()
        r.to_track()
        for _ in range(10):
            r.step()
        self.assertEqual(r.m.decision.action, "DESCEND")
        lock = r.m.guide.lock
        stamp = r.t + 100.05
        r.m.observation("FI01", True, Fix(stamp, (.09, 0., 0.), 0., 15), stamp, stamp, r.t+.05)
        self.assertEqual(r.step().data[1], (0., 0., 0., 0.))
        self.assertEqual(r.m.decision.action, "HOLD")
        self.assertEqual(r.step().data[1][2], 0.)
        self.assertEqual(r.m.decision.action, "ALIGN")
        self.assertIs(r.m.guide.lock, lock)
        r.center = (.08, 0., 0.)
        for _ in range(35):
            r.step()
        self.assertEqual(r.m.phase, "FAILED")
        self.assertIn("inconsistent with lock", r.m.reason)
        self.assertNotIn("LAND", r.cmds)
        self.assertNotIn("RELEASE", r.cmds)

    def test_stale_images_mask_or_outside_capture(self):
        for reason in ("no_frame", "two", "three", "far", "low", "nan", "wrong_id", "same_frame"):
            with self.subTest(reason=reason):
                r = Rig()
                r.to_visual()
                if reason == "two":
                    r.mask = 3
                if reason == "three":
                    r.mask = 13
                if reason == "far":
                    r.center = (0.50, 0., 0.)
                if reason == "low":
                    r.center = (0., 0., 0.5)
                if reason == "nan":
                    r.center = (math.nan, 0., 0.)
                sample = r.t + 100.05
                for _ in range(32):
                    if reason in ("wrong_id", "same_frame"):
                        key = "FI02" if reason == "wrong_id" else "FI01"
                        stamp = sample if reason == "same_frame" else r.t + 100.05
                        r.m.observation(key, True, Fix(stamp, r.center, 0., 15), stamp, r.t+100.05, r.t+0.05)
                    r.step(camera=reason not in ("no_frame", "same_frame", "wrong_id"))
                self.assertEqual(r.m.phase, "FAILED")
                self.assertEqual(r.cmds.count("POSE"), 1)
                self.assertNotIn("LAND", r.cmds)

    def test_anomalous_landing_inhibits_release(self):
        for disturbed in [(0.18, 0., 0.36, 0., 0.), (0., 0., -0.47, 0., 0.),
                          (0., 0., 0.88, 0., 0.), (0., 0., 0.21, 0., 0.28)]:
            r = Rig()
            r.to_request()
            r.m.land_response(True, r.t+0.05)
            r.pose = disturbed
            r.step()
            r.pose = (0., 0., 0.1, 0., 0.)
            r.armed, r.ctrl, r.ground = False, "LANDED", GROUND
            r.step()
            self.assertEqual(r.m.phase, "FAILED")
            self.assertNotIn("RELEASE", r.cmds)

    def test_interlocks_sticky(self):
        for event in ("rearm", "lost_ground", "controller", "no_servo", "disconnect",
                      "stale_fcu", "stale_ground", "stale_ctrl", "ros_reset"):
            with self.subTest(event=event):
                r = Rig()
                r.to_delay()
                if event == "rearm":
                    r.m.fcu(True, True, "OFFBOARD", r.t+100.02, r.t+100.02, r.t+0.02)
                if event == "lost_ground":
                    r.m.ground(AIR, r.t+100.02, r.t+100.02, r.t+0.02)
                if event == "disconnect":
                    r.m.fcu(False, False, "", 0., r.t+100., r.t)
                if event == "controller":
                    r.m.controller("state", "WAIT_FCU", r.t)
                if event == "no_servo":
                    r.step(servo=False)
                if event == "ros_reset":
                    r.step(clock=1.)
                if event.startswith("stale_"):
                    for _ in range(28):
                        r.step(skip=(event[6:],))
                for _ in range(60):
                    r.step()
                self.assertEqual(r.m.phase, "FAILED")
                self.assertNotIn("RELEASE", r.cmds)
