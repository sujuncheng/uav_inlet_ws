from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np
import yaml

from inlet_vision.board import Board
from inlet_vision.geometry import Camera
from inlet_vision.synthetic import DOWN, K, SIZE, Station

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT / "src/inlet_vision"


class BenchTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        path = Path(temp.name)
        self.yaml = path / "calibration.yaml"
        self.photo, self.overlay = path / "raw.png", path / "detected.png"
        self.config = {
            "image_width": SIZE[0], "image_height": SIZE[1],
            "camera_matrix": {"data": K.flatten().tolist()},
            "distortion_model": "plumb_bob",
            "distortion_coefficients": {"data": [0.] * 5},
            "rectification_matrix": {"data": np.eye(3).flatten().tolist()},
            "projection_matrix": {"data": np.column_stack((K, np.zeros(3))).flatten().tolist()}}
        self.args = ["--calibration", str(self.yaml), "--mount",
                     "0.025", "-0.012", "-0.05", "0", "0.70710678", "0", "0.70710678"]
        self.camera = Camera(SIZE, K, [0]*5, "plumb_bob", [0.025, -0.012, -0.05], DOWN)
        self.station = Station(Board.load(VISION / "config/board.yaml"), VISION / "markers")

    def tool(self, name, *extra):
        self.yaml.write_text(yaml.safe_dump(self.config))
        return subprocess.run([sys.executable, str(ROOT / "tools" / name), *self.args, *map(str, extra)],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, encoding="utf8", timeout=15)

    def test_offline_photo_and_calibrated_view(self):
        check = self.tool("check_view.py")
        self.assertEqual(check.returncode, 0, check.stdout)
        image = self.station.render(self.camera, np.array([0.09, -0.04, -1.0]), 0.19)
        self.assertTrue(cv2.imwrite(str(self.photo), image))
        before = self.photo.read_bytes()
        check = self.tool("check_photo.py", "--photo", self.photo, "--output", self.overlay)
        self.assertEqual(check.returncode, 0, check.stdout)
        self.assertIn("FI01  有效码 UDLR", check.stdout)
        self.assertRegex(check.stdout, r"前 \+(89|90|91)\.\d mm  左 -(39|40|41)\.\d mm")
        self.assertEqual(cv2.imread(str(self.overlay)).shape, (720, 1280, 3))
        self.assertEqual(self.photo.read_bytes(), before)

    def test_incomplete_photo_and_mismatched_calibration(self):
        image = self.station.render(self.camera, np.array([0., 0., -1.0]), 0, "UD")
        self.assertTrue(cv2.imwrite(str(self.photo), image))
        check = self.tool("check_photo.py", "--photo", self.photo, "--output", self.overlay)
        self.assertNotEqual(check.returncode, 0)
        self.assertIn("only 2 code(s)", check.stdout)
        self.assertFalse(self.overlay.exists())
        self.config["image_width"] = 1000
        check = self.tool("check_photo.py", "--photo", self.photo)
        self.assertNotEqual(check.returncode, 0)
        self.assertIn("分辨率", check.stdout)
        self.config["image_width"] = SIZE[0]
        self.config["camera_matrix"]["data"][4] = 1400
        self.assertNotEqual(self.tool("check_view.py").returncode, 0)
        del self.config["projection_matrix"]
        self.assertNotEqual(self.tool("check_view.py").returncode, 0)
