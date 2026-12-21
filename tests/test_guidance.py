from dataclasses import replace
import math
import unittest

from inlet_mission.guidance import Fix, Guidance, Nav
from test_mission import CFG

NAV = Nav(0., 0., 1., 0., 0., 0.)


class TestGuidance(unittest.TestCase):
    def guide(self, nav=NAV, **params):
        self.g = Guidance(replace(CFG.approach, **params), nav, 1., 0.)
        self.t = 0.

    def observe(self, center, yaw=0., nav=NAV, settled=True, dt=0.1, tracking=True):
        self.t += dt
        stamp = 1. + self.t
        fix = None if center is None else Fix(stamp, center, yaw, 13)
        return self.g.update(fix, nav, settled, stamp, self.t, tracking)

    def until(self, action, *args, **kwargs):
        for _ in range(10):
            d = self.observe(*args, **kwargs)
            if d and d.action == action:
                return d
        self.fail("expected guidance decision")

    def test_step_limits_and_yaw(self):
        self.guide()
        act = self.until("ALIGN", (0.24, -0.18, 0.), math.pi/3)
        self.assertEqual(act.action, "ALIGN")
        self.assertAlmostEqual(math.hypot(*act.velocity[:2]), CFG.approach.max_xy_mps)
        self.assertEqual(act.velocity[2], 0.)
        self.assertAlmostEqual(math.degrees(act.velocity[3]), 15.)
        nav = replace(NAV, yaw=math.radians(179))
        self.guide(nav)
        act = self.until("DESCEND", (0., 0., 0.), math.radians(-179), nav)
        self.assertEqual(act.action, "DESCEND")
        self.assertAlmostEqual(act.velocity[2], -0.14)
        self.assertAlmostEqual(math.degrees(act.velocity[3]), 3.2)

    def test_outlet_and_fixed_heading(self):
        nav = replace(NAV, z=0.63, yaw=math.pi/2)
        self.guide(nav, outlet_xy_m=[0.12, 0.04], align_yaw=False)
        result = self.until("LAND", (-0.04, 0.12, 0.), 0.5, nav)
        self.assertEqual(result.action, "LAND")
        self.assertAlmostEqual(result.error, 0.)

    def test_unstable_resets(self):
        self.guide()
        for _ in range(5):
            self.assertIsNone(self.observe((0., 0., 0.), tracking=False))
        self.assertIsNone(self.observe(None))
        for nav in (replace(NAV, speed=0.3), replace(NAV, tilt=0.3), NAV):
            for _ in range(12):
                self.assertIsNone(self.observe((0., 0., 0.), nav=nav, settled=nav != NAV, tracking=False))
        self.assertIsNone(self.observe((0., 0., 0.), tracking=False))
        self.assertIsNone(self.observe((0., 0., 0.), dt=0.45, tracking=False))
        self.assertEqual(self.g.count, 1)

    def test_slow_map_drift_and_sudden_jump(self):
        self.guide()
        self.until("ACQUIRED", (0.09, 0., 0.), tracking=False)
        for i in range(30):
            self.assertIsNotNone(self.observe((0.09+i*0.003, 0., 0.)))
        self.assertAlmostEqual(self.g.last_valid, self.t)
        last = self.g.last_valid
        for _ in range(20):
            self.assertIsNone(self.observe((-0.12, 0., 0.)))
        self.assertEqual(last, self.g.last_valid)

    def test_no_descent_when_error_or_airborne_state_unstable(self):
        self.guide()
        for i in range(25):
            decision = self.observe((0.065 if i % 2 else 0.038, 0., 0.))
            if decision:
                self.assertEqual(decision.action, "ALIGN")
        self.assertEqual(self.g.check_timeout(90), "visual approach timeout")
