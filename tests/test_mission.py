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
    def __init__(self, cfg=CFG, count=1):
        self.t = 10.
        self.ctrl, self.armed, self.ground = "HOVER", True, AIR
        self.pose = (0., 0., 0.62, 0., 0.)
        self.center = (0., 0., 0.)
        self.mask = 15
        self.cmds = []
        route = Route([(0., 0., 0.62, None)]*count, "map", 5., 10., 20.)
        self.m = Mission(route, cfg, self.t, 54321)

    def step(self, dt=0.1, *, accepted=True, reached=True, arrived=True, camera=True, skip=(),
             links=True, servo=True, speed=0., clock=None):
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
            fix = Fix(ros, self.center, 0., self.mask) if self.mask else None
            m.observation("FI01", True, fix, ros, ros, now)
        cmd = m.tick(now, round(ros*1e9), links, servo)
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
        self.assertEqual(r.m.guide.count, 0)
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

    def test_no_blind_descent_or_auto_resume(self):
        r = Rig()
        r.pose = (0., 0., 1., 0., 0.)
        for _ in range(30):
            cmd = r.step()
            if cmd and cmd.kind == "VELOCITY" and cmd.data[1][2] < 0:
                break
        self.assertLess(cmd.data[1][2], 0.)
        r.mask = 3
        self.assertEqual(r.step().data[1], (0., 0., 0., 0.))
        r.mask = 15
        self.assertEqual(r.step().data[1][2], 0.)
        for _ in range(36):
            r.step(camera=False)
        self.assertEqual(r.m.phase, "FAILED")
        self.assertEqual(r.cmds.count("RESUME"), 1)
        self.assertNotIn("LAND", r.cmds)

    def test_stale_images_mask_or_outside_capture(self):
        for reason in ("no_frame", "two", "far", "low", "nan", "wrong_id", "same_frame"):
            with self.subTest(reason=reason):
                r = Rig()
                r.to_visual()
                if reason == "two":
                    r.mask = 3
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
