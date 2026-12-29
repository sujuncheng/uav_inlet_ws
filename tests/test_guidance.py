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

    def track(self, nav=NAV, dt=0.1, pose_stamp=None, fresh=True):
        self.t += dt
        return self.g.track(nav, pose_stamp or (1. + self.t), fresh=fresh)

    def test_position_limits_and_shortest_yaw(self):
        self.guide()
        self.lock((.24, -.18, 0.), math.pi/3)
        self.assertEqual(self.track().reference, (0., 0., 1., 0.))
        act = self.track(dt=.1)
        self.assertEqual(act.action, "ALIGN")
        self.assertAlmostEqual(math.hypot(*act.reference[:2]), .1*CFG.approach.max_xy_mps)
        self.assertEqual(act.reference[2], 1.)
        self.assertAlmostEqual(math.degrees(act.reference[3]), 1.5)
        self.assertEqual(act.velocity, STOP)
        nav = replace(NAV, yaw=math.radians(179))
        self.guide(nav)
        self.lock(yaw=math.radians(-179), nav=nav)
        self.track(nav)
        self.assertAlmostEqual(math.degrees(self.track(nav).reference[3]), -179.5)
        for _ in range(7):
            act = self.track(nav)
        self.assertEqual(act.action, "DESCEND")
        self.assertLess(act.reference[2], 1.)
        self.assertIsNone(act.reference[3])

    def test_outlet_and_fixed_heading(self):
        nav = replace(NAV, z=0.63, yaw=math.pi/2)
        self.guide(nav, outlet_xy_m=[0.12, 0.04], align_yaw=False)
        center = (-0.04, 0.12, 0.)
        self.lock(center, 0.5, nav)
        for _ in range(9):
            result = self.track(nav)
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

    def test_lock_uses_capture_spacing_not_processing_delay_plus_period(self):
        self.guide()
        # Five correct samples at 5 Hz, each 180 ms old. The previous image
        # temporarily exceeds 350 ms while the next one is being processed.
        for i in range(1, 41):
            t = i * .025
            fix = Fix(1+t-.18, CENTER, 0., 15) if i % 8 == 0 else None
            d = self.g.acquire(fix, NAV, True, 1+t, t)
        self.assertEqual(d.action, "ACQUIRED")
        self.assertEqual(len(self.g.samples), 5)

    def test_individually_stale_or_widely_spaced_frames_cannot_lock(self):
        self.guide()
        for i in range(10):
            now = 1.+i*.1
            self.assertIsNone(self.g.acquire(Fix(now-.36, CENTER, 0., 15), NAV, True, now, now-1))
        self.assertFalse(self.g.samples)
        self.g.acquire(Fix(2., CENTER, 0., 15), NAV, True, 2.25, 1.25)
        self.g.acquire(Fix(2.4, CENTER, 0., 15), NAV, True, 2.45, 1.45)
        self.assertEqual([f.stamp for f in self.g.samples], [2.4])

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

    def test_position_and_visual_deadlines_are_independent(self):
        self.guide()
        self.lock((.09, 0., 0.))
        lock = self.g.lock
        for _ in range(50):
            d = self.track()
            self.assertIs(self.g.lock, lock)
            self.assertEqual(self.g.check_timeout(self.t), "")
        self.assertAlmostEqual(d.reference[0], .09)
        self.assertEqual(self.g.check_timeout(self.g.p.timeout_s), "")
        self.assertEqual(self.g.check_timeout(self.g.locked_at+self.g.p.track_timeout_s+.01),
                         "position approach timeout")
        self.guide()
        self.assertEqual(self.g.check_timeout(self.g.p.timeout_s), "visual acquisition timeout")

    def test_no_descent_when_error_or_speed_unstable(self):
        self.guide()
        self.lock()
        for i in range(25):
            nav = replace(NAV, x=.085 if i % 2 else .038)
            self.assertEqual(self.track(nav).action, "ALIGN")
        for _ in range(25):
            d = self.track(replace(NAV, speed=.13))
            self.assertEqual((d.action, d.detail), ("ALIGN", "speed"))
            self.assertEqual(d.reference[2], 1.)

    def test_height_drift_does_not_move_alignment_reference(self):
        self.guide()
        self.lock((.13, 0., 0.))
        for i in range(169):
            d = self.track(replace(NAV, z=1.+.00117*i))
            self.assertEqual(d.reference[2], 1.)
            self.assertEqual(d.action, "ALIGN")
        self.assertAlmostEqual(d.reference[0], .13)
        self.assertAlmostEqual(d.height, 1.19656)

    def test_no_false_stability_or_ramp_on_cached_pose(self):
        self.guide()
        self.lock()
        t = 1. + self.t
        for _ in range(15):
            self.assertEqual(self.track(pose_stamp=t).action, "ALIGN")
        self.assertEqual(self.g.nav_count, 1)
        for _ in range(10):
            d = self.track()
        self.assertEqual(d.action, "DESCEND")
        for _ in range(8):
            self.assertEqual(self.track(pose_stamp=self.g.ref_stamp).reference, d.reference)

    def test_small_oscillation_no_stop_but_large_error_brakes_and_recovers(self):
        self.guide()
        self.lock()
        z = 1.
        for i in range(13):
            d = self.track(replace(NAV, x=.0551 if i % 2 else .0549, speed=.09, z=z))
            if i >= 7:  # 3 XY steps to target plus 4 intervals of stable samples
                self.assertEqual(d.action, "DESCEND")
                self.assertAlmostEqual(z - d.reference[2], .014)
            z = d.reference[2]
        d = self.track(replace(NAV, x=.098, speed=.16, z=z))
        self.assertEqual(d.action, "DESCEND")
        d = self.track(replace(NAV, x=.115, z=z))
        self.assertEqual((d.action, d.detail, d.reference), ("ALIGN", "xy", (0., 0., z, None)))
        for _ in range(8):
            d = self.track(replace(NAV, x=.095, z=z))
            self.assertEqual(d.reference, (0., 0., z, None))
        for _ in range(5):
            d = self.track(replace(NAV, x=.075, z=z, yaw=.21))
        self.assertEqual(d.action, "DESCEND")
        self.assertIsNone(d.reference[3])
        self.assertLess(d.reference[2], z)

    def test_descent_lead_is_bounded_and_never_lands_on_setpoint_alone(self):
        self.guide()
        self.lock()
        for i in range(160):
            d = self.track(dt=.5)
            self.assertGreaterEqual(d.reference[2], .85)
            self.assertNotEqual(d.action, "LAND")
        self.assertAlmostEqual(d.reference[2], .85)
        self.assertEqual(d.action, "DESCEND")

    def test_no_visual_stream_and_low_handoff_still_needs_stable_navigation(self):
        nav = replace(NAV, z=.62)
        self.guide(nav)
        self.lock(nav=nav)
        for _ in range(10):
            d = self.track(replace(nav, x=.075))
        self.assertEqual((d.action, d.detail), ("SETTLE", "final xy"))
        for stale in (False, True):
            d = self.track(replace(nav, tilt=.45), fresh=not stale)
            self.assertEqual(d.action, "HOLD")
            self.assertEqual(d.reference[:3], (0., 0., .62))
        for _ in range(8):
            self.assertNotEqual(self.track(nav).action, "LAND")
        self.assertEqual(self.track(nav).action, "LAND")

    def test_yaw_required_before_first_descent_only_even_after_recovery(self):
        self.guide()
        self.lock()
        drift = replace(NAV, yaw=math.radians(9))
        for _ in range(15):
            d = self.track(drift)
            self.assertEqual(d.action, "ALIGN")
            self.assertEqual(d.detail, "yaw")
        for _ in range(10):
            d = self.track(replace(NAV, yaw=math.radians(1)))
        self.assertEqual((d.action, d.reference[3]), ("DESCEND", None))
        self.assertEqual(self.track(drift).action, "DESCEND")
        self.assertEqual(self.track(drift, fresh=False).action, "HOLD")
        for _ in range(60):
            d = self.track(replace(drift, z=.63))
            self.assertIsNone(d.reference[3])
        self.assertEqual(d.action, "LAND")

    def test_rebound_restarts_settle_timer_and_slow_required(self):
        self.guide()
        self.lock()
        for i in range(37):
            d = self.track(replace(NAV, z=max(.62, 1.-.014*i)))
        self.assertEqual(d.action, "LAND")
        self.assertEqual(self.track(replace(NAV, z=.68)).action, "DESCEND")
        for _ in range(4):
            self.assertEqual(self.track(replace(NAV, z=.64)).action, "SETTLE")
        self.assertEqual(self.track(replace(NAV, z=.64, speed=.2)).detail, "speed")
        for _ in range(4):
            self.assertEqual(self.track(replace(NAV, z=.64)).action, "SETTLE")
        self.assertEqual(self.track(replace(NAV, z=.64)).action, "LAND")

    def test_no_rotating_xy_goal_with_offset_after_descent(self):
        self.guide(outlet_xy_m=[.15, 0.])
        self.lock((.15, 0., 0.))
        for _ in range(9):
            d = self.track()
        self.assertEqual(d.action, "DESCEND")
        d = self.track(replace(NAV, yaw=.4))
        self.assertEqual((d.error, *d.reference[:2], d.reference[3]), (0., 0., 0., None))

    def test_low_lock_still_aligns_yaw_before_direct_land(self):
        nav = replace(NAV, z=.6)
        self.guide(nav)
        self.lock(yaw=.3, nav=nav)
        for _ in range(20):
            d = self.track(nav)
            self.assertEqual(d.action, "ALIGN")
        self.assertAlmostEqual(d.reference[3], .3)
        for _ in range(9):
            d = self.track(replace(nav, yaw=.3))
        self.assertEqual(d.action, "LAND")
        self.assertEqual(d.reference[2], .6)
