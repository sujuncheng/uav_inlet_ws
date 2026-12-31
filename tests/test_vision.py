import math
from itertools import combinations
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from inlet_vision.board import Board, DIRECTIONS
from inlet_vision.decode import detect
from inlet_vision.geometry import Camera, PoseHistory, estimate, framing_target, predicted_centers, rotation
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

    def test_fi675_print_and_gazebo_share_the_same_modules(self):
        textures = VISION.parent / "inlet_bringup/models/inlet_labels/materials/textures"
        for key, image in self.station.codes.items():
            tile = cv2.imread(str(textures / (key + ".png")), cv2.IMREAD_GRAYSCALE)
            np.testing.assert_array_equal(image, tile, err_msg=key)

    def test_zbar_from_printed_pixels(self):
        center = np.array([0.063, -0.046, 0.12])
        for yaw, attitude, height, visible in [
                (0., (0., 0., 0.), 1., "UDLR"), (0.42, (0.06, -0.05, -0.2), 1.12, "UDLR"),
                (-2.94, (0, 0, 0.8), 1.35, "ULR"), (2.98, (0, 0, 0), 0.99, "UDL"),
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

    def test_corner_layout_keeps_true_heading_at_nominal_mount_with_motion_blur(self):
        # Field camera 90 mm forward, 110 mm down. The body is 90 mm behind
        # the hole and 1.50 m above the board; yaw is along the front edge normal.
        c = camera((0., 0., 1.39))
        for angle in (-10, 10):
            with self.subTest(angle=angle):
                yaw = math.radians(angle)
                raw = self.station.render(c, np.zeros(3), yaw)
                blurred = cv2.filter2D(raw, -1, np.ones((1, 5), np.float32) / 5)
                found = estimate(self.board, c, detect(blurred, self.board, retry_empty=True))
                self.assertEqual(found.mask, 15)
                np.testing.assert_allclose(found.center, np.zeros(3), atol=.008)
                self.assertAlmostEqual(found.yaw, yaw, delta=math.radians(.5))

    def test_individually_measured_centers_locate_hole_not_label_centroid(self):
        from dataclasses import replace
        centers = dict(self.board.centers_m, U=[.222, .225], L=[-.24, .222])
        board = replace(self.board, centers_m=centers)
        c = camera((.01, .04, 1.4))
        pairs = []
        for key, xy in centers.items():
            pts = np.asarray(xy) + .063 * np.array([[1,1], [1,-1], [-1,-1], [-1,1]])
            pairs.append((board.payload(key), c.project(np.column_stack((pts, np.zeros(4))))))
        fix = estimate(board, c, pairs)
        np.testing.assert_allclose(fix.center, np.zeros(3), atol=1e-8)
        self.assertAlmostEqual(fix.yaw, 0.)
        with self.assertRaises(ValueError):
            estimate(self.board, c, pairs)

    def test_empty_retry_is_bounded_and_never_combines_two_reads(self):
        image = np.zeros((60, 80), np.uint8)
        poly = np.array([[9., 9.], [27., 9.], [27., 27.], [9., 27.]])
        pair = [(self.board.payload(d), poly) for d in "UD"]
        with patch("inlet_vision.decode._read", return_value=[]) as read:
            self.assertEqual(detect(image, self.board), [])
            self.assertEqual(read.call_count, 1)
        for first in ([], [(self.board.payload("L"), poly)]):
            with patch("inlet_vision.decode._read", side_effect=[first, pair]) as read:
                retry = detect(image, self.board, retry_empty=True)
                self.assertEqual(read.call_count, 2)
                self.assertEqual([k for k, _ in retry], [k for k, _ in pair])
                np.testing.assert_allclose(retry[0][1], poly/1.5)
        with patch("inlet_vision.decode._read", return_value=pair+pair) as read:
            self.assertEqual(len(detect(image, self.board, retry_empty=True)), 4)
            self.assertEqual(read.call_count, 1)  # duplicate ids stay invalid

    def test_wrong_duplicate_incomplete_and_damaged(self):
        c = camera((0., 0., 1.39))
        image = self.station.render(c, np.zeros(3), 0.0)
        pairs = sorted(detect(image), key=lambda pair: pair[0])
        self.assertEqual(len(pairs), 4)
        for bad in [pairs[0:2], pairs + pairs[:1], [], [(p.replace(self.board.station, "OTHER"), v) for p, v in pairs],
                    [(pairs[0][0], pairs[1][1]), (pairs[1][0], pairs[0][1])] + pairs[2:],
                    [(pairs[0][0], pairs[0][1] + 18)] + pairs[1:],
                    [(pairs[0][0], pairs[0][1] * np.nan)] + pairs[1:]]:
            with self.assertRaises(ValueError):
                estimate(self.board, c, bad)
        self.assertEqual(estimate(self.board, c, pairs + [("ignore", [])]).mask, 15)

    def test_all_six_pairs_locate_missing_tags_without_promoting_them(self):
        c = camera((1.09, -.02, 1.), (.03, -.06, .50), dist=(-.2, .1, .003, -.001, .01))
        body = np.array([1., -.02, 1.11])
        center = np.array([1.14, -.06, .03])
        angle = -2.72
        labels = {}
        for i, d in enumerate(DIRECTIONS):
            xy = np.asarray(self.board.corners(d)) * np.exp(1j*angle)
            pixels = c.project(center + np.column_stack((xy.real, xy.imag, np.zeros(4))))
            labels[d] = (self.board.payload(d), np.roll(pixels[::-1], i, axis=0))
        for visible in combinations(DIRECTIONS, 2):
            with self.subTest(pair=visible):
                tags = [labels[k] for k in visible]
                with self.assertRaises(ValueError):
                    estimate(self.board, c, tags)
                fix = estimate(self.board, c, tags, allow_framing=True)
                self.assertEqual(fix.mask, sum(1 << DIRECTIONS.index(k) for k in visible))
                np.testing.assert_allclose(fix.center, center, atol=1e-5)
                self.assertAlmostEqual(fix.yaw, angle, places=5)
                predictions = predicted_centers(self.board, c, fix)
                self.assertEqual(set(predictions), set(DIRECTIONS) - set(visible))
                for d, uv in predictions.items():
                    xy = self.board.centers[d] * np.exp(1j*angle)
                    actual = c.project((center + [xy.real, xy.imag, 0.])[None, :])[0]
                    np.testing.assert_allclose(uv, actual, atol=.02)
                move = framing_target(c, body, fix) - body[:2]
                # After translating the camera, the board center must project to its principal point.
                pixel = c.project((center - [*move, 0.])[None, :])[0]
                np.testing.assert_allclose(pixel, c.k[:2, 2], atol=.02)

        for invalid in ([labels["U"]], [labels["D"], labels["D"]],
                        [labels["U"], ("OTHER-R", labels["R"][1])],
                        [labels["L"], (labels["R"][0], labels["R"][1] + 70.)]):
            with self.assertRaises(ValueError):
                estimate(self.board, c, invalid, allow_framing=True)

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
