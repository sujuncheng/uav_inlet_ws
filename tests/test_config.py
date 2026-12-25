import copy
from pathlib import Path
import tempfile
import unittest

import yaml

from inlet_mission.settings import Settings
from inlet_vision.board import Board
from inlet_vision.config import read_yaml

SRC = Path(__file__).resolve().parents[1] / "src"


class TestConfig(unittest.TestCase):
    def test_duplicate_keys(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "case.yaml"
            path.write_text("release:\n  angles_deg: [1, 2, 3]\n  angles_deg: [4, 5, 6]\n")
            with self.assertRaises(ValueError):
                read_yaml(path)

    def test_sim_start_defaults_to_automatic_and_accepts_manual(self):
        raw = read_yaml(SRC / "inlet_mission/config/mission.yaml")
        raw.pop("sim_auto_start", None)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "case.yaml"
            for override, expected in [({}, True), ({"sim_auto_start": True}, True),
                                      ({"sim_auto_start": False}, False)]:
                path.write_text(yaml.safe_dump(dict(raw, **override)))
                settings = Settings.load(path)
                self.assertIs(settings.sim_auto_start, expected)
                self.assertFalse(settings.physical_verified)

    def test_broken_controls_rejected(self):
        data = read_yaml(SRC / "inlet_mission/config/mission.yaml")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "case.yaml"
            for section, name, value in [
                    ("release", "angles_deg", [0, 180]), ("release", "angles_deg", [1, 2, True]),
                    ("release", "angles_deg", [85, 185, 0]), ("release", "angles_deg", [145, 90., 90]),
                    ("release", "ack_timeout_s", 0), ("release", "post_disarm_delay_s", -1),
                    ("release", "post_disarm_delay_s", float("nan")), ("release", "capture_radius_m", 0.01),
                    ("approach", "max_xy_mps", 3.5), ("approach", "max_descent_mps", float("inf")),
                    ("approach", "align_yaw", "yes"), ("approach", "outlet_xy_m", [0., "1"]),
                    ("approach", "max_height_m", 0.3), ("approach", "stable_frames", 1),
                    ("approach", "min_codes", 2), ("approach", "min_codess", 3),
                    (None, "sim_auto_start", "false"), (None, "sim_auto_start", 0),
                    (None, "sim_auto_start", None), (None, "sim_auto_star", False),
                    (None, "physical_verified", "true"), (None, "station", "fi/test")]:
                with self.subTest(name=name, value=value):
                    case = copy.deepcopy(data)
                    (case[section] if section else case)[name] = value
                    path.write_text(yaml.safe_dump(case))
                    with self.assertRaises((TypeError, ValueError)):
                        Settings.load(path)

    def test_default_geometry_and_station(self):
        data = read_yaml(SRC / "inlet_vision/config/board.yaml")
        board = Board(**data)
        settings = Settings.load(SRC / "inlet_mission/config/mission.yaml")
        self.assertFalse(settings.physical_verified)
        self.assertEqual(settings.station, board.station)
        self.assertAlmostEqual(board.paper_m, 0.174)
        for name, val in [("symbol_size_m", -1), ("radius_lr_m", 0.02),
                          ("station", "ABCD-22"), ("min_codes", 1),
                          ("max_camera_height_m", 0.01), ("max_rms_px", 9)]:
            with self.assertRaises(ValueError, msg=name):
                Board(**dict(data, **{name: val}))
