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
MOUNT = [.09, 0., -.11, 0., .70710678, 0., .70710678]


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
        # Exercise the packaged FI675 print geometry independently of local overrides.
        self.args = ["--board", str(VISION / "config/board.yaml"),
                     "--config", str(ROOT / "src/inlet_mission/config/mission.yaml"),
                     "--calibration", str(self.yaml), "--mount", *map(str, MOUNT)]
        self.camera = Camera(SIZE, K, [0]*5, "plumb_bob", MOUNT[:3], DOWN)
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
        self.assertIn("FI675  有效码 UDLR", check.stdout)
        self.assertRegex(check.stdout, r"前 \+(89|90|91)\.\d mm  左 -(39|40|41)\.\d mm")
        self.assertEqual(cv2.imread(str(self.overlay)).shape, (*SIZE[::-1], 3))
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
        # A 50 mm symbol at 0.89 m projects to only 30 px at this focal length.
        for key in ("camera_matrix", "projection_matrix"):
            data = self.config[key]["data"]
            data[0] = data[4 if key == "camera_matrix" else 5] = 540.
        check = self.tool("check_view.py")
        self.assertNotEqual(check.returncode, 0)
        self.assertIn("码边过小", check.stdout)
        self.config["camera_matrix"]["data"] = K.flatten().tolist()
        del self.config["projection_matrix"]
        self.assertNotEqual(self.tool("check_view.py").returncode, 0)

    def test_all_inspection_tools_use_one_base_vehicle_without_hardware(self):
        vehicle = self.yaml.parent / "test vehicle"
        camera = vehicle / "camera"
        camera.mkdir(parents=True)
        (camera / "camera.yaml").write_text(yaml.safe_dump({"width": SIZE[0], "height": SIZE[1]}))
        (camera / "intrinsics.yaml").write_text(yaml.safe_dump(self.config))
        (camera / "extrinsics.yaml").write_text(yaml.safe_dump({"mount_xyz_q": MOUNT}))
        (vehicle / "servo").mkdir()
        (vehicle / "servo/servo.yaml").write_text(yaml.safe_dump(dict(
            port="/dev/ttyTEST", baud=57600, position_flu_m=[.05, -.02, -.12], channel=1,
            idle_deg=[90, 90, 90], closed_deg=90, open_deg=120, ack_timeout_s=1.)))
        image = self.station.render(self.camera, np.array([.09, -.04, -1.0]), .19)
        self.assertTrue(cv2.imwrite(str(self.photo), image))
        board = ["--board", str(VISION / "config/board.yaml")]
        config = ["--config", str(ROOT / "src/inlet_mission/config/mission.yaml")]
        photo = ["--photo", str(self.photo)]
        for tool, options, expected in (
                ("tools/check_view.py", config, "最少可见"),
                ("tools/check_photo.py", config + photo, "有效码 UDLR"),
                ("start_vision.sh", ["--level", "--headless", *photo], "LEVEL   F +")):
            with self.subTest(tool=tool):
                result = subprocess.run(["bash" if tool.endswith(".sh") else sys.executable, str(ROOT / tool), "--vehicle", str(vehicle),
                                         *board, *options], cwd="/", text=True, capture_output=True, timeout=15)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn(str(camera / "intrinsics.yaml"), result.stdout)
                self.assertIn(str(camera / "extrinsics.yaml"), result.stdout)
                self.assertIn(expected, result.stdout)
                if tool.endswith("check_photo.py"):
                    self.assertRegex(result.stdout, r"投放口投影  前 \+(39|40|41)\.\d mm  左 -(19|20|21)\.\d mm")
        # A pair can guide the view, but must never inflate the ordinary fix count.
        pair = self.station.render(self.camera, np.array([.09, -.04, -1.0]), .19, "UL")
        self.assertTrue(cv2.imwrite(str(self.photo), pair))
        result = subprocess.run(["bash", str(ROOT / "start_vision.sh"), "--vehicle", str(vehicle),
                                 *board, "--level", "--headless", *photo], cwd="/",
                                text=True, capture_output=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("FRAMING", result.stdout)
        self.assertIn("NEED UDLR TO LOCK", result.stdout)
        self.assertIn("有效定位 0.0%", result.stdout)
