import math
from dataclasses import replace
from pathlib import Path
import unittest

from inlet_mission.guidance import Fix, Guidance, Nav
from inlet_mission.mission import Mission, GROUND, AIR
from inlet_mission.settings import Settings, Route, servo_profile

CFG = Settings.load(Path(__file__).resolve().parents[1] / "src/inlet_mission/config/mission.yaml").with_servo(
    servo_profile(sim=True))


class Rig:
    """Fake two independent clocks, controller receipts, FCU, camera and serial link."""
    def __init__(self, cfg=CFG, count=1, servo=True, manual_start=False):
        self.t = 10.
        self.servo = servo
        self.ctrl, self.armed, self.ground = "HOVER", True, AIR
        self.pose = (0., 0., 0.62, 0., 0.)
        self.center = (0., 0., 0.)
        self.framing_xy = ()
        self.mask = 15
        self.cmds = []
        route = Route([(0., 0., 0.62, None)]*count, "map", 5., 10., 20.)
        self.m = Mission(route, cfg, self.t, 54321, manual_start=manual_start)

    def step(self, dt=0.1, *, accepted=True, reached=True, arrived=True, camera=True, skip=(),
             links=True, servo=None, speed=0., clock=None):
        self.t = round(self.t + dt, 6)
        now, ros = self.t, self.t + 100 if clock is None else clock
        m = self.m
        if self.ctrl == "AUTO":
            self.ctrl = "POSE_CTRL"
        flight = self.ctrl in ("HOVER", "POSE_CTRL", "VEL_CTRL", "POSE_REF")
        if "ctrl" not in skip:
            m.controller("state", self.ctrl, now)
            m.controller("ready", flight, now)
        if "fcu" not in skip:
            mode = "POSCTL" if self.ctrl == "WAIT_OFFBOARD" else ("AUTO.LAND" if m.cfg.autoland else "OFFBOARD")
            m.fcu(True, self.armed, "OFFBOARD" if flight or self.ctrl == "PAUSED" else mode,
                  ros, ros, now)
        if "ground" not in skip:
            m.ground(self.ground, ros, ros, now)
        if "pose" not in skip:
            pose = self.pose if self.armed or not m.cfg.autoland else (*self.pose[:2], 0.055, *self.pose[3:])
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
            m.observation(m.cfg.station, True, fix, ros, ros, now)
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
            elif cmd.kind == "REFERENCE":
                self.ctrl = "POSE_REF"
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
            if self.m.phase == "TRACK" and self.m.stream_owned:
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


class TestOffboardTouchdown(unittest.TestCase):
    def approach(self, release=True, speed=.30, limit=.21):
        cfg = replace(CFG, autoland=False, release_enabled=release, disarm_height_m=limit,
                      approach=replace(CFG.approach, touchdown_speed_mps=speed))
        r = Rig(cfg, servo=release)
        # Keep the map altitude distinct from the height above the board.
        r.center = (0., 0., .40)
        r.pose = (0., 0., 1.02, 0., 0.)
        r.to_visual()
        for _ in range(40):
            # ExtendedState normally arrives less often than pose or speed.
            out = r.step(skip=("ground",) if r.m.phase == "TOUCHDOWN" else ())
            if r.m.descent_ros:
                self.assertEqual(r.m.phase, "TOUCHDOWN")
                self.assertEqual(out.kind, "VELOCITY")
                self.assertEqual(out.data[1][2:], (-speed, 0.))
                self.assertEqual(r.cmds.count("HOVER"), 2)
                self.assertNotIn("LAND", r.cmds)
                return r
        self.fail((r.m.phase, r.m.reason, r.cmds))

    def lower(self, r, height=.18):
        while r.pose[2] > r.center[2] + height:
            z = max(r.center[2]+height, r.pose[2]-.03)
            r.pose = (.002, -.003, z, .06, .01)
            cmd = r.step(camera=False)
            self.assertEqual(cmd.kind, "VELOCITY", r.m.reason)
            self.assertEqual(cmd.data[1][-1], 0.)
            self.assertNotIn("DISARM", r.cmds)

    def request(self, r):
        self.lower(r)
        r.ground = GROUND
        self.assertEqual(r.step(camera=False).kind, "DISARM")
        self.assertEqual(r.m.phase, "LANDING")
        self.assertEqual(r.cmds.count("DISARM"), 1)
        self.assertNotIn("LAND", r.cmds)

    def test_one_request_after_ground_then_actual_disarm_and_delay(self):
        for release in (True, False):
            r = self.approach(release, speed=.28)
            self.request(r)
            r.m.land_response(True, r.t+.03)
            for _ in range(5):
                cmd = r.step(camera=False)
                self.assertEqual(cmd.data[1], (0., 0., 0., 0.))
                self.assertEqual(r.m.phase, "LANDING")
            r.armed, r.ctrl = False, "DISARMED"
            r.step(camera=False)
            self.assertEqual(r.m.phase, "DELAY" if release else "COMPLETE", r.m.reason)
            if release:
                for _ in range(60):
                    cmd = r.step(camera=False)
                    if cmd and cmd.kind == "RELEASE":
                        break
                self.assertGreaterEqual(r.t-r.m.delay_at, r.m.cfg.release.post_disarm_delay_s)
                r.m.ack(r.m.release_id, r.t+.04)
            self.assertEqual(r.m.phase, "COMPLETE")
            self.assertEqual(r.cmds.count("RELEASE"), int(release))
            self.assertEqual(r.cmds.count("DISARM"), 1)
            self.assertNotIn("LAND", r.cmds)

    def test_height_alone_or_ground_alone_cannot_disarm(self):
        for fault in ("air", "too_high", "limit", "jump", "moving", "tilt", "unknown", "stale", "lost"):
            with self.subTest(fault=fault):
                r = self.approach(limit=.17 if fault == "limit" else .21)
                self.lower(r, .25 if fault == "too_high" else .18)
                r.ground = AIR if fault == "air" else 0 if fault == "unknown" else GROUND
                if fault == "jump":
                    r.pose = (.18, 0., .58, 0., 0.)
                if fault == "tilt":
                    r.pose = (0., 0., .58, 0., .4)
                r.step(dt=.28, skip=("pose",) if fault == "stale" else (),
                       speed=.25 if fault == "moving" else 0., links=fault != "lost")
                if fault == "air":
                    self.assertEqual(r.m.phase, "TOUCHDOWN")
                    r.step(dt=21., camera=False)
                self.assertEqual(r.m.phase, "FAILED", fault)
                self.assertFalse({"DISARM", "LAND", "RELEASE"} & set(r.cmds))

    def test_ground_disarm_does_not_turn_any_disarm_into_a_landing(self):
        for fault in ("unexpected", "rejected", "timeout", "takeover", "withdrawn", "landed", "rearm"):
            with self.subTest(fault=fault):
                r = self.approach()
                if fault == "unexpected":
                    r.ctrl, r.armed, r.ground = "DISARMED", False, GROUND
                    r.step()
                    self.assertNotIn("DISARM", r.cmds)
                else:
                    self.request(r)
                    if fault == "timeout":
                        r.step(dt=2.1)
                    else:
                        r.m.land_response(fault != "rejected", r.t+.05)
                        r.ctrl = {"takeover": "RELEASED", "landed": "LANDED"}.get(fault, "DISARMED")
                        r.armed, r.ground = False, AIR if fault == "withdrawn" else GROUND
                        r.step()
                        if fault == "rearm":
                            r.armed = True
                            r.step()
                    self.assertEqual(r.cmds.count("DISARM"), 1)
                self.assertEqual(r.m.phase, "FAILED", fault)
                self.assertNotIn("RELEASE", r.cmds)

    def test_no_autoland_on_waypoint_timeout_without_a_lock(self):
        r = Rig(replace(CFG, autoland=False))
        r.step()
        for _ in range(102):
            r.step(reached=False)
        self.assertEqual(r.m.phase, "FAILED")
        self.assertFalse({"DISARM", "LAND", "RELEASE"} & set(r.cmds))

    def test_brake_descent_only_while_authority_is_still_held(self):
        for fault in ("pose", "pilot", "link", "revoked", "stale"):
            with self.subTest(fault=fault):
                r = self.approach()
                r.step(dt=.28, skip=("pose",))
                self.assertEqual(r.m.phase, "FAILED")
                now = r.t + (.6 if fault == "stale" else .01)
                if fault == "pilot":
                    r.m.fcu(True, True, "POSCTL", now+100, now+100, now)
                elif fault == "link":
                    r.m.fcu(False, True, "OFFBOARD", now+100, now+100, now)
                elif fault == "revoked":
                    r.m.controller("state", "RELEASED", now)
                cmd = r.m.brake_on_failure(now, round((now+100)*1e9))
                if fault == "pose":
                    self.assertEqual(cmd.kind, "VELOCITY")
                    self.assertEqual(cmd.data[1], (0., 0., 0., 0.))
                else:
                    self.assertIsNone(cmd)

    def test_touchdown_pauses_vertical_travel_outside_xy_window(self):
        r = self.approach()
        for x in (.06, .12, .13, .08):
            r.pose = (x, 0., r.pose[2], .10, 0.)
            cmd = r.step(camera=False)
            self.assertEqual(cmd.kind, "VELOCITY", r.m.reason)
            vx, vy, vz, rate = cmd.data[1]
            self.assertLess(vx, 0.)
            self.assertLessEqual(abs(vx), r.m.cfg.approach.coarse_max_xy_mps)
            self.assertEqual((vy, rate), (0., 0.))
            self.assertEqual(vz, -.30 if x <= .11 else 0.)
        self.assertNotIn("LAND", r.cmds)

    def test_ground_after_xy_drift_inside_pusher_range_does_not_require_airborne_alignment(self):
        r = self.approach(release=False)
        self.lower(r)
        # Ground at 94 mm offset, with a valid height and slow motion. A
        # second 70 mm handoff check here would leave the vehicle armed.
        r.pose = (.094, 0., .58, 0., 0.)
        r.ground = GROUND
        self.assertEqual(r.step(camera=False, speed=.105).kind, "DISARM")
        r.m.land_response(True, r.t+.03)
        r.armed, r.ctrl = False, "DISARMED"
        r.step(camera=False)
        self.assertEqual(r.m.phase, "COMPLETE")
        self.assertNotIn("RELEASE", r.cmds)

    def test_outside_pusher_capture_range_aborts_offboard_descent(self):
        r = self.approach()
        for x in (.06, .12, .16):
            r.pose = (x, 0., r.pose[2], 0., 0.)
            r.step(camera=False)
        self.assertEqual(r.m.phase, "FAILED")
        self.assertIn("outside pusher capture radius", r.m.reason)
        self.assertFalse({"DISARM", "LAND", "RELEASE"} & set(r.cmds))

    def test_old_ground_sample_predating_descent_cannot_authorize_disarm(self):
        r = self.approach()
        for height in (.54, .46, .38, .30, .22, .18):
            r.pose = (0., 0., .4+height, 0., 0.)
            r.step(skip=("ground",), camera=False)
        # Delayed packet is newer than the last AIR packet and younger than
        # the freshness limit, but was captured before the descent command.
        stamp = r.m.descent_ros - .01
        r.m.ground(GROUND, stamp, r.t+100, r.t)
        self.assertEqual(r.m.stamps["ground"], stamp)
        r.step(dt=.05, skip=("ground",), camera=False)
        self.assertEqual(r.m.phase, "FAILED")
        self.assertIn("ground report", r.m.reason)
        self.assertNotIn("DISARM", r.cmds)


class TestMission(unittest.TestCase):
    def test_physical_waits_for_pilot_without_using_equipment_timeout(self):
        r = Rig(manual_start=True)
        r.armed, r.ctrl, r.ground = False, "WAIT_OFFBOARD", GROUND
        for _ in range(100):
            self.assertIsNone(r.step())
        self.assertTrue(r.m.waiting_for_pilot)
        self.assertEqual(r.m.phase, "WAIT")
        self.assertFalse(r.cmds)
        r.armed = True
        self.assertIsNone(r.step())
        r.ctrl = "HOVER"
        self.assertEqual(r.step().kind, "POSE")
        self.assertEqual(r.m.phase, "ROUTE")

    def test_physical_refuses_already_armed_and_missing_devices_still_time_out(self):
        r = Rig(manual_start=True)
        self.assertIsNone(r.step())
        self.assertIn("解锁", r.m.reason)
        r = Rig(manual_start=True)
        r.armed, r.ctrl, r.ground = False, "WAIT_OFFBOARD", GROUND
        for _ in range(60):
            self.assertIsNone(r.step(camera=False))
        self.assertIn("startup timeout", r.m.reason)
        self.assertFalse(r.m.waiting_for_pilot)
        self.assertFalse(r.cmds)

    def test_physical_hover_can_arrive_before_the_armed_heartbeat(self):
        r = Rig(manual_start=True)
        r.armed, r.ctrl, r.ground = False, "WAIT_OFFBOARD", GROUND
        self.assertIsNone(r.step())
        r.ctrl = "HOVER"
        self.assertIsNone(r.step(skip=("fcu",)))
        r.armed = True
        self.assertIsNone(r.step(links=False))
        self.assertEqual(r.step().kind, "POSE")

    def test_physical_fcu_disconnect_invalidates_the_pilot_gate(self):
        r = Rig(manual_start=True)
        r.armed, r.ctrl, r.ground = False, "WAIT_OFFBOARD", GROUND
        self.assertIsNone(r.step())
        self.assertTrue(r.m.waiting_for_pilot)
        self.assertIsNone(r.step(dt=3., skip=("fcu",)))
        self.assertFalse(r.m.waiting_for_pilot)
        r.armed, r.ctrl = True, "HOVER"
        self.assertIsNone(r.step())
        self.assertEqual(r.m.phase, "FAILED")

    def test_landing_only_never_commands_a_servo_even_if_present(self):
        for connected in (False, True):
            with self.subTest(connected=connected):
                r = Rig(replace(CFG, release_enabled=False), count=3, servo=connected)
                r.to_request()
                self.assertEqual(r.cmds.count("POSE"), 3)
                self.assertIn("REFERENCE", r.cmds)
                self.assertNotIn("VELOCITY", r.cmds)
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
        r.m.observation("OTHER", True, None, 110., 110., 10.)
        r.step(camera=False)
        self.assertIn("站号", str(r.m.wait_reasons))
        self.assertIn("未解锁", str(r.m.wait_reasons))
        self.assertIn("OFFBOARD", str(r.m.wait_reasons))
        r.m.observation(r.m.cfg.station, False, None, 110.1, 110.1, 10.1, reason="no synchronized map pose")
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
                       "DISARMED", "LAND_FAILED", "LANDING", "LANDED", "VEL_CTRL", "POSE_REF"):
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

    def test_detector_exit_from_lock_through_descent_and_landing(self):
        r = Rig(replace(CFG, release_enabled=False), count=3, servo=False)
        r.pose = (0., 0., 1., 0., 0.)
        r.to_visual()
        for _ in range(15):
            r.step()
            if r.m.guide.lock:
                break
        self.assertEqual(r.m.phase, "PAUSING")
        locked = r.m.guide.lock
        for _ in range(50):  # longer than lost_timeout_s without a single image
            cmd = r.step(camera=False)
        self.assertIs(r.m.guide.lock, locked)
        self.assertEqual(r.m.decision.action, "DESCEND")
        self.assertEqual(cmd.kind, "REFERENCE")
        self.assertAlmostEqual(cmd.data[1][2], .85)  # Lead limited while vehicle lags
        for i in range(1, 8):
            r.pose = (0., 0., 1.-.054*i, math.radians(1.4*i), 0.)
            cmd = r.step(camera=False)
            self.assertIsNone(cmd.data[1][3])
        for _ in range(30):
            r.step(camera=False)
            if r.m.phase == "LANDING":
                break
        self.assertEqual(r.m.phase, "LANDING")
        self.assertEqual(r.cmds.count("LAND"), 1)
        r.m.land_response(True, r.t)
        r.ctrl, r.ground, r.armed = "LANDED", GROUND, False
        r.step(camera=False)
        self.assertEqual(r.m.phase, "COMPLETE")
        self.assertNotIn("RELEASE", r.cmds)

    def test_logged_flights_with_feedback_oscillation_land_once(self):
        # Use recorded lock geometry plus synthetic bounded measurement variation,
        # not a claim to have recovered the real flight's missing trajectory.
        for center, offset, z, yaw in (((1.5614, 1.8733, -.1479), .243, 1.0051, 1.58),
                                      ((1.4569, 1.8843, -.1517), .049, 1.0233, .19)):
            with self.subTest(center=center):
                r = Rig(replace(CFG, release_enabled=False), count=3, servo=False)
                r.center = center
                r.pose = (center[0]-offset, center[1], z, math.radians(yaw), 0.)
                r.to_visual()
                lock = None
                actions = []
                speed = 0.
                for k in range(400):
                    cmd = r.step(dt=.05, speed=speed, camera=r.m.guide.lock is None)
                    if r.m.phase == "LANDING":
                        break
                    if r.m.phase != "TRACK":
                        continue
                    if lock is None:
                        lock = r.m.guide.lock
                    self.assertIs(r.m.guide.lock, lock)
                    actions.append(r.m.decision.action)
                    if cmd and cmd.kind == "REFERENCE":
                        x, y, ref_z, heading = cmd.data[1]
                        dx = .0551 if k % 2 else .0549
                        if "DESCEND" in actions:
                            self.assertIsNone(heading)
                            self.assertEqual((x, y), center[:2])
                        else:
                            self.assertAlmostEqual(ref_z, z)
                        # Follow the reference with a persistent 5.5 cm bias.
                        r.pose = (min(x, center[0]-dx), y, ref_z, r.pose[3] if heading is None else heading, 0.)
                        speed = .09
                self.assertEqual(r.m.phase, "LANDING", r.m.reason)
                self.assertEqual(r.cmds.count("POSE"), 3)
                self.assertNotIn("VELOCITY", r.cmds)
                self.assertEqual(r.cmds.count("LAND"), 1)
                self.assertNotIn("HOLD", actions)
                self.assertNotIn("ALIGN", actions[actions.index("DESCEND"):])
                self.assertLess(r.m.decision.error, CFG.approach.final_xy_tolerance_m)
                self.assertNotIn("RELEASE", r.cmds)

    def test_reference_must_be_acknowledged_and_retained(self):
        for fault in ("HOVER", "VEL_CTRL", "POSE_CTRL", "RELEASED"):
            with self.subTest(fault=fault):
                r = Rig()
                r.to_track()
                r.ctrl = fault
                r.step()
                self.assertEqual(r.m.phase, "FAILED")
                self.assertNotIn("LAND", r.cmds)
        r = Rig()
        r.to_visual()
        for _ in range(25):
            if r.m.phase == "TRACK":
                r.ctrl = "HOVER"
            r.step()
        self.assertEqual(r.m.phase, "FAILED")
        self.assertIn("did not accept POSE_REF", r.m.reason)
        self.assertNotIn("LAND", r.cmds)

    def test_timeout_outside_bounds_never_forces_landing(self):
        r = Rig()
        r.to_track()
        r.pose = (.09, 0., 1., 0., 0.)
        for _ in range(410):
            r.step(camera=False)
            if r.m.done:
                break
        self.assertEqual(r.m.phase, "FAILED")
        self.assertEqual(r.m.reason, "position approach timeout")
        self.assertNotIn("LAND", r.cmds)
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
                self.assertEqual(r.cmds.count("HOVER"), 2)
                self.assertEqual(r.cmds.count("RESUME"), 2)
                self.assertEqual(r.cmds[-1], "REFERENCE")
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
                    self.assertEqual(cmd.kind, "REFERENCE")
                    self.assertEqual(cmd.data[1][:3], r.pose[:3])
                    self.assertEqual(r.m.decision.action, "HOLD")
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

    def test_late_images_and_wrong_station_do_not_override_a_map_lock(self):
        r = Rig()
        r.to_track()
        lock = r.m.guide.lock
        last_image = r.m.stamps["image"]
        r.center = (.29, .03, -.12)
        for _ in range(40):
            stamp = r.t + 100.05
            r.m.observation("OTHER", False, None, stamp, stamp, r.t+.05)
            r.step()
        self.assertIs(r.m.guide.lock, lock)
        self.assertEqual(r.m.stamps["image"], last_image)
        self.assertEqual(r.m.decision.action, "DESCEND")
        self.assertNotIn("LAND", r.cmds)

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
                        key = "OTHER" if reason == "wrong_id" else r.m.cfg.station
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
