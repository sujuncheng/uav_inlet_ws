import math
from pathlib import Path
import unittest

import cv2
import numpy as np

from inlet_vision.board import Board, DIRECTIONS
from inlet_vision.decode import detect
from inlet_vision.geometry import Camera, PoseHistory, estimate, rotation
from inlet_vision.synthetic import DOWN, K, SIZE, Station

VISION = Path(__file__).resolve().parents[1] / "src/inlet_vision"


def camera(xyz=(0, 0, 1), angle=(0, 0, 0), k=K, dist=(0,)*5):
    return Camera(SIZE, k, dist, "plumb_bob", xyz,
                  cv2.Rodrigues(np.asarray(angle, float))[0] @ DOWN)


class VisionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = Board.load(VISION / "config/board.yaml")
        cls.station = Station(cls.board, VISION / "markers")

    def test_zbar_from_printed_pixels(self):
        center = np.array([0.063, -0.046, 0.12])
        for yaw, attitude, height, visible in [
                (0., (0., 0., 0.), 1., "UDLR"), (0.42, (0.06, -0.05, -0.2), 1.12, "UDLR"),
                (-2.94, (0, 0, 0.8), 0.92, "ULR"), (2.98, (0, 0, 0), 0.99, "UDL"),
                (1.7, (0, 0, 0), 1.1, "DLR"), (-1.2, (0, 0, 0), 1.1, "UDR")]:
            with self.subTest(yaw=yaw, visible=visible):
                c = camera((0.035, -0.013, height), attitude)
                image = self.station.render(c, center, yaw, visible)
                pairs = detect(image, self.board)
                found = estimate(self.board, c, pairs)
                self.assertEqual(found.mask, sum(1 << DIRECTIONS.index(d) for d in visible))
                self.assertLess(np.linalg.norm(found.center - center), 0.008)
                self.assertLess(abs(math.remainder(found.yaw-yaw, 2*math.pi)), 0.02)

    def test_oblique_distortion_and_corner_order(self):
        c = camera((1.2, -0.28, 1.1), (0.09, 0.12, 1.8), dist=(-0.29, 0.12, 0.003, -0.002, 0.01))
        center = np.array([1.1, -0.25, 0.04])
        pairs = []
        for i, d in enumerate(DIRECTIONS):
            xy = np.asarray(self.board.corners(d)) * np.exp(-2.34j)
            pixels = c.project(center + np.column_stack((xy.real, xy.imag, np.zeros(4))))
            pairs.append((self.board.payload(d), np.roll(pixels[::-1], i, axis=0)))
        result = estimate(self.board, c, pairs)
        np.testing.assert_allclose(result.center, center, atol=1e-5)
        self.assertAlmostEqual(result.yaw, -2.34, places=5)

    def test_wrong_duplicate_incomplete_and_damaged(self):
        c = camera()
        image = self.station.render(c, np.zeros(3), 0.0)
        pairs = sorted(detect(image), key=lambda pair: pair[0])
        self.assertEqual(len(pairs), 4)
        for bad in [pairs[0:2], pairs + pairs[:1], [], [(p.replace("FI01", "FI02"), v) for p, v in pairs],
                    [(pairs[0][0], pairs[1][1]), (pairs[1][0], pairs[0][1])] + pairs[2:],
                    [(pairs[0][0], pairs[0][1] + 18)] + pairs[1:],
                    [(pairs[0][0], pairs[0][1] * np.nan)] + pairs[1:]]:
            with self.assertRaises(ValueError):
                estimate(self.board, c, bad)
        self.assertEqual(estimate(self.board, c, pairs + [("ignore", [])]).mask, 15)

    def test_interpolation_and_calibration(self):
        history = PoseHistory()
        self.assertTrue(history.add(1.0, [0]*3, [0, 0, 0, 1]))
        self.assertTrue(history.add(1.1, [1]*3, [0, 0, 0, -1]))
        self.assertFalse(history.add(1.05, [9]*3, [0, 0, 0, 1]))
        p, r = history.at(1.05)
        np.testing.assert_allclose(p, [0.5]*3)
        np.testing.assert_allclose(r, np.eye(3))
        self.assertIsNone(history.at(1.2))
        history.add(1.3, [1]*3, [0, 0, 0, 1])
        self.assertIsNone(history.at(1.2))
        with self.assertRaises(ValueError):
            rotation([0]*4)
        with self.assertRaises(ValueError):
            camera(k=np.zeros((3, 3)))
        with self.assertRaises(ValueError):
            camera(dist=[0, 0, 0, 0, float("nan")])
        with self.assertRaises(ValueError):
            camera(angle=(math.pi, 0, 0))
