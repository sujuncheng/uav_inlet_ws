from dataclasses import replace
import math
import unittest

from inlet_mission.guidance import Fix, Guidance, Nav, STOP
from test_mission import CFG

NAV = Nav(0., 0., 1., 0., 0., 0.)
CENTER = (0., 0., 0.)


class TestGuidance(unittest.TestCase):
    def guide(self, nav=NAV, **params):
        self.g = Guidance(replace(CFG.approach, **params), nav, 1., 0.)
        self.t = 0.

    def acquire(self, center=CENTER, yaw=0., nav=NAV, settled=True, dt=0.1, mask=15):
        self.t += dt
        stamp = 1. + self.t
        fix = None if center is None else Fix(stamp, center, yaw, mask)
        return self.g.acquire(fix, nav, settled, stamp, self.t)

    def lock(self, center=CENTER, yaw=0., nav=NAV):
        for _ in range(10):
            d = self.acquire(center, yaw, nav)
            if d:
                self.assertEqual(d.action, "ACQUIRED")
                return
        self.fail("expected a four-code lock")

    def track(self, nav=NAV, center=CENTER, yaw=0., mask=13, dt=0.1, pose_stamp=None):
        self.t += dt
        stamp = 1. + self.t
        if center is not None:
            self.g.review(Fix(stamp, center, yaw, mask), stamp, self.t)
        return self.g.track(nav, pose_stamp or stamp, stamp, self.t)

    def test_step_limits_and_yaw(self):
        self.guide()
        center = (0.24, -0.18, 0.)
        self.lock(center, math.pi/3)
        act = self.track(NAV, center, math.pi/3)
        self.assertEqual(act.action, "ALIGN")
        self.assertAlmostEqual(math.hypot(*act.velocity[:2]), CFG.approach.max_xy_mps)
        self.assertEqual(act.velocity[2], 0.)
        self.assertAlmostEqual(math.degrees(act.velocity[3]), 15.)
        nav = replace(NAV, yaw=math.radians(179))
        self.guide(nav)
        self.lock(yaw=math.radians(-179), nav=nav)
        for _ in range(9):
            act = self.track(nav, yaw=math.radians(-179))
        self.assertEqual(act.action, "DESCEND")
        self.assertAlmostEqual(act.velocity[2], -0.14)
        self.assertAlmostEqual(math.degrees(act.velocity[3]), 3.2)

    def test_outlet_and_fixed_heading(self):
        nav = replace(NAV, z=0.63, yaw=math.pi/2)
        self.guide(nav, outlet_xy_m=[0.12, 0.04], align_yaw=False)
        center = (-0.04, 0.12, 0.)
        self.lock(center, 0.5, nav)
        for _ in range(9):
            result = self.track(nav, center, 0.5)
        self.assertEqual(result.action, "LAND")
        self.assertAlmostEqual(result.error, 0.)

    def test_stable_acquisition_filters_outlier_and_wraps_heading(self):
        self.guide(stable_frames=4, stable_time_s=0.4)
        for x, angle in [(0., 179.), (.01, -179.), (.25, 170.)]:
            self.assertIsNone(self.acquire((x, 0., 0.), math.radians(angle)))
        self.assertIsNone(self.acquire(mask=13))
        self.assertIsNone(self.acquire((.02, .01, .02), math.radians(179.)))
        d = self.acquire((.03, .01, .02), math.radians(-179.))
        self.assertEqual(d.action, "ACQUIRED")
        self.assertEqual(len(self.g.samples), 4)
        self.assertAlmostEqual(abs(self.g.lock.yaw), math.pi)
        for got, expected in zip(self.g.lock.center, (.015, .005, .010)):
            self.assertAlmostEqual(got, expected)
        self.assertIsNone(self.acquire((.04, .04, 0.)))  # cannot re-lock
        self.assertEqual(len(self.g.samples), 4)

    def test_unstable_resets_and_duplicate_does_not_count(self):
        self.guide()
        for _ in range(5):
            self.assertIsNone(self.acquire())
        f = self.g.samples[-1]
        self.assertIsNone(self.g.acquire(f, NAV, True, f.stamp, self.t))
        self.assertEqual(len(self.g.samples), 5)
        for nav in (replace(NAV, speed=0.3), replace(NAV, tilt=0.3), NAV):
            for _ in range(12):
                self.assertIsNone(self.acquire(nav=nav, settled=nav != NAV))
        self.assertIsNone(self.acquire())
        self.assertIsNone(self.acquire(dt=0.45))
        self.assertEqual(len(self.g.samples), 1)

    def test_lock_is_immutable_even_under_slow_drift(self):
        self.guide()
        self.lock((.09, 0., 0.))
        lock = self.g.lock
        for i in range(1, 31):
            d = self.track(center=(.09+i*.003, 0., 0.))
            self.assertIs(self.g.lock, lock)
            if i < 15:
                self.assertAlmostEqual(d.velocity[0], .09*self.g.p.xy_gain)
            if i > 15:
                self.assertEqual(d.velocity, STOP)
                self.assertEqual(d.action, "HOLD")
        last = self.g.last_valid
        for _ in range(20):
            self.assertEqual(self.track(center=(-.12, 0., 0.)).velocity, STOP)
        self.assertEqual(last, self.g.last_valid)
        self.assertEqual(self.g.check_timeout(self.t), "visual target inconsistent with lock")

    def test_no_descent_when_error_or_speed_unstable(self):
        self.guide()
        self.lock()
        for i in range(25):
            nav = replace(NAV, x=.065 if i % 2 else .038)
            self.assertEqual(self.track(nav).action, "ALIGN")
        for _ in range(25):
            self.assertEqual(self.track(replace(NAV, speed=.11)).action, "ALIGN")
        self.assertEqual(self.g.check_timeout(90), "visual approach timeout")

    def test_motion_updates_without_new_images_and_without_following_noise(self):
        self.guide()
        self.lock((.08, 0., 0.))
        d = self.track(center=(.09, .01, .01), yaw=.04)
        self.assertAlmostEqual(d.velocity[0], .08*self.g.p.xy_gain)
        self.assertEqual(d.velocity[1:], (0., 0., 0.))
        d = self.track(replace(NAV, x=.09, yaw=.04), center=None)
        self.assertLess(d.velocity[0], 0.)  # reversed across fixed target
        self.assertLess(d.velocity[3], 0.)
        self.assertEqual(d.velocity[2], 0.)
        self.assertAlmostEqual(d.height, 1.)

    def test_no_false_stability_on_cached_pose(self):
        self.guide()
        self.lock()
        pose_stamp = 1. + self.t
        for _ in range(15):
            d = self.track(pose_stamp=pose_stamp)
            self.assertEqual(d.action, "ALIGN")
        self.assertEqual(self.g.nav_count, 1)

    def test_recovery_requires_distinct_matching_fixes(self):
        self.guide()
        self.lock()
        self.assertEqual(self.track(yaw=.11).action, "HOLD")
        self.assertEqual(self.track().action, "HOLD")
        f = self.g.reviews[-1]
        self.g.review(f, f.stamp, self.t)
        self.assertEqual(len(self.g.reviews), 1)
        self.assertEqual(self.track(center=None).action, "HOLD")
        self.assertEqual(self.track().action, "ALIGN")
        self.assertEqual(self.track(center=None, dt=.36).velocity, STOP)
        self.assertEqual(self.track().action, "HOLD")
        self.assertEqual(self.track().action, "ALIGN")

    def test_landing_requires_current_low_observations_and_both_tolerances(self):
        nav = replace(NAV, z=.63)
        self.guide(nav)
        self.lock(nav=nav)
        for _ in range(10):
            # Within the 45 mm identity gate but outside 30 mm handoff tolerance
            self.assertEqual(self.track(nav, (.04, 0., 0.)).action, "SETTLE")
        self.assertEqual(self.track(nav).action, "SETTLE")
        self.assertEqual(self.track(nav, None).action, "SETTLE")
        self.assertEqual(self.track(nav).action, "LAND")

    def test_low_camera_loss_cannot_trigger_landing_on_a_timer(self):
        nav = replace(NAV, z=.63)
        self.guide(nav)
        self.lock(nav=nav)
        for _ in range(7):
            self.assertEqual(self.track(nav).action, "SETTLE")
        for _ in range(3):
            self.assertEqual(self.track(nav, None).action, "SETTLE")
        self.assertEqual(self.track(nav, None).action, "HOLD")

    def test_height_hysteresis_keeps_small_rebound_in_settle(self):
        self.guide()
        self.lock()
        for _ in range(10):
            d = self.track()
        self.assertEqual(d.action, "DESCEND")
        for height, expected in ((.646, "DESCEND"), (.644, "DESCEND"), (.629, "SETTLE"),
                                 (.636, "SETTLE"), (.644, "SETTLE"), (.646, "ALIGN")):
            d = self.track(replace(NAV, z=height))
            self.assertEqual(d.action, expected)
            if expected != "DESCEND":
                self.assertEqual(d.velocity[2], 0.)

    def test_min_codes_applies_to_reviews(self):
        self.guide(min_codes=4)
        self.lock()
        for _ in range(10):
            self.assertNotEqual(self.track(mask=13).action, "DESCEND")
        self.assertEqual(self.g.hold_reason, "visual review expired")
