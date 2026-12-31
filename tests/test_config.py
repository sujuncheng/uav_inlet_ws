import copy
from pathlib import Path
import tempfile
import unittest

import yaml

from inlet_mission.settings import Settings, servo_profile
from inlet_vision.board import Board
from inlet_vision.config import read_yaml

SRC = Path(__file__).resolve().parents[1] / "src"


class TestConfig(unittest.TestCase):
    def test_servo_parameters_only_come_from_the_selected_base_vehicle(self):
        path = SRC / "inlet_mission/config/mission.yaml"
        settings = Settings.load(path)
        self.assertIsNone(settings.release.angles_deg)
        with tempfile.TemporaryDirectory() as folder:
            vehicle = Path(folder)
            with self.assertRaisesRegex(ValueError, "servo.yaml"):
                servo_profile(vehicle=vehicle)
            source = vehicle / "servo/servo.yaml"
            source.parent.mkdir()
            profile = dict(servo_profile(sim=True), port="/dev/ttyTEST", channel=4, open_deg=116,
                           idle_deg=[60, 70, 80, 90, 100, 110], position_flu_m=[.04, -.02, -.12], ack_timeout_s=2.)
            source.write_text(yaml.safe_dump(profile))
            cfg = settings.with_servo(servo_profile(vehicle=vehicle))
            self.assertEqual(cfg.release.angles_deg, [60, 70, 80, 90, 116, 110])
            self.assertEqual(cfg.approach.outlet_xy_m, [.04, -.02])
            self.assertEqual(cfg.release.ack_timeout_s, 2.)
            with self.assertRaisesRegex(ValueError, "simulated"):
                servo_profile(sim=True, snapshot=source.parent)
            source.write_text(yaml.safe_dump(dict(profile, channel=6)))
            with self.assertRaisesRegex(ValueError, "channel"):
                servo_profile(vehicle=vehicle)
            for section, key, value in [("approach", "outlet_xy_m", [0., 0.]),
                                        ("release", "angles_deg", [90]*3), ("release", "ack_timeout_s", 1.)]:
                case = read_yaml(path)
                case[section][key] = value
                old = vehicle / "mission.yaml"
                old.write_text(yaml.safe_dump(case))
                with self.assertRaisesRegex(ValueError, "servo/servo.yaml"):
                    Settings.load(old)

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

    def test_older_local_profiles_get_the_same_lock_guards(self):
        data = read_yaml(SRC / "inlet_mission/config/mission.yaml")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "mission.yaml"
            data["approach"].update(min_codes=3, review_frames=2)
            for key in ("max_pose_step_m", "max_yaw_step_deg",
                        "coarse_max_xy_mps", "coarse_timeout_s", "pause_xy_m",
                        "track_max_speed_mps", "track_stable_time_s", "track_timeout_s"):
                data["approach"].pop(key, None)
            path.write_text(yaml.safe_dump(data))
            cfg = Settings.load(path)
            self.assertEqual(cfg, Settings.load(SRC / "inlet_mission/config/mission.yaml"))
            self.assertFalse(hasattr(cfg.approach, "review_frames"))
            self.assertFalse(hasattr(cfg.approach, "min_codes"))
            self.assertAlmostEqual(cfg.approach.max_pose_step_m, .1)
            self.assertAlmostEqual(cfg.approach.max_yaw_step_deg, 12.)
            self.assertAlmostEqual(cfg.approach.coarse_max_xy_mps, .06)
            self.assertAlmostEqual(cfg.approach.coarse_timeout_s, 10.)

    def test_broken_controls_rejected(self):
        data = read_yaml(SRC / "inlet_mission/config/mission.yaml")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "case.yaml"
            for section, name, value in [
                    ("release", "angles_deg", [0, 180]), ("release", "angles_deg", [1, 2, True]),
                    ("release", "angles_deg", [85, 185, 0]), ("release", "angles_deg", [145, 90., 90]),
                    ("release", "ack_timeout_s", 0), ("release", "post_disarm_delay_s", -1),
                    ("release", "post_disarm_delay_s", float("nan")), ("release", "capture_radius_m", 0.01),
                    ("approach", "pause_xy_m", .079), ("approach", "pause_xy_m", .39),
                    ("approach", "track_max_speed_mps", -1.), ("approach", "track_max_speed_mps", .31),
                    ("approach", "track_timeout_s", .1), ("approach", "track_stable_time_s", 0.),
                    ("approach", "max_xy_mps", 3.5), ("approach", "max_descent_mps", float("inf")),
                    ("approach", "align_yaw", "yes"), ("approach", "outlet_xy_m", [0., "1"]),
                    ("approach", "max_height_m", 0.3), ("approach", "stable_frames", 1),
                    ("approach", "review_frames", 1), ("approach", "review_frames", 2.0),
                    ("approach", "max_pose_step_m", 0), ("approach", "max_pose_step_m", 2.),
                    ("approach", "max_yaw_step_deg", True), ("approach", "max_yaw_step_deg", 90.),
                    ("approach", "coarse_max_xy_mps", .3), ("approach", "coarse_timeout_s", -1.),
                    ("approach", "min_codes", 2), ("approach", "min_codess", 3),
                    (None, "autoland", "false"), (None, "autoland", 1), (None, "autoland", None),
                    (None, "disarm_height_m", True), (None, "disarm_height_m", 0.),
                    (None, "disarm_height_m", .6), (None, "disarm_height_m", float("nan")),
                    ("approach", "touchdown_speed_mps", 0.), ("approach", "touchdown_speed_mps", .45),
                    (None, "sim_auto_start", "false"), (None, "sim_auto_start", 0),
                    (None, "release_enabled", "false"), (None, "release_enabled", 0),
                    (None, "release_enabled", None), (None, "release_enable", False),
                    (None, "sim_auto_start", None), (None, "sim_auto_star", False),
                    (None, "physical_verified", "true"), (None, "station", "fi/test")]:
                with self.subTest(name=name, value=value):
                    case = copy.deepcopy(data)
                    (case[section] if section else case)[name] = value
                    path.write_text(yaml.safe_dump(case))
                    with self.assertRaises((TypeError, ValueError)):
                        Settings.load(path)

    def test_release_mode_is_explicit(self):
        raw = read_yaml(SRC / "inlet_mission/config/mission.yaml")
        self.assertIs(raw.pop("release_enabled"), True)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "case.yaml"
            path.write_text(yaml.safe_dump(raw))
            with self.assertRaisesRegex(ValueError, "release_enabled"):
                Settings.load(path)
            for enabled in (False, True):
                path.write_text(yaml.safe_dump(dict(raw, release_enabled=enabled)))
                self.assertIs(Settings.load(path).release_enabled, enabled)

    def test_autoland_default_and_explicit_ground_limit(self):
        raw = read_yaml(SRC / "inlet_mission/config/mission.yaml")
        self.assertIs(raw.pop("autoland"), True)
        self.assertAlmostEqual(raw.pop("disarm_height_m"), .21)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "mission.yaml"
            p.write_text(yaml.safe_dump(raw))
            self.assertIs(Settings.load(p).autoland, True)
            raw["autoland"] = False
            p.write_text(yaml.safe_dump(raw))
            with self.assertRaisesRegex(ValueError, "disarm_height_m"):
                Settings.load(p)
            raw["disarm_height_m"] = .20
            p.write_text(yaml.safe_dump(raw))
            self.assertFalse(Settings.load(p).autoland)
            raw["release"]["landed_max_height_m"] = .18
            p.write_text(yaml.safe_dump(raw))
            with self.assertRaisesRegex(ValueError, "disarm_height_m"):
                Settings.load(p)

    def test_legacy_cross_is_rejected_before_flight(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "board.yaml"
            p.write_text("station: FI675\nradius_ud_m: 0.085\nradius_lr_m: 0.085\n")
            with self.assertRaisesRegex(ValueError, "十字布局"):
                Board.load(p)

    def test_default_geometry_and_station(self):
        data = read_yaml(SRC / "inlet_vision/config/board.yaml")
        board = Board(**data)
        settings = Settings.load(SRC / "inlet_mission/config/mission.yaml")
        self.assertFalse(settings.physical_verified)
        self.assertEqual(settings.station, board.station)
        self.assertEqual(board.station, "FI675")
        self.assertEqual(board.symbol_size_m, .126)
        self.assertEqual(board.centers, {"U": .23+.23j, "D": -.23-.23j, "L": -.23+.23j, "R": .23-.23j})
        self.assertAlmostEqual(board.paper_m, .174)
        for name, val in [("symbol_size_m", -1), ("centers_m", {"U": [0., 0.]}),
                          ("centers_m", dict(board.centers_m, U=[-.23, .23])),
                          ("centers_m", dict(board.centers_m, R=[.05, -.23])),
                          ("centers_m", dict(board.centers_m, U=[.26, .23])),
                          ("centers_m", dict(board.centers_m, L=[-.20, .23])),
                          ("centers_m", dict(board.centers_m, D=[-.23, float("nan")])),
                          ("centers_m", dict(board.centers_m, D=[-.23, True])),
                          ("centers_m", dict(board.centers_m, L=[-.23])),
                          ("station", "ABCD-22"), ("min_codes", 1),
                          ("max_camera_height_m", 0.01), ("max_rms_px", 9)]:
            with self.assertRaises(ValueError, msg=name):
                Board(**dict(data, **{name: val}))

    def test_fi675_profiles_share_corner_geometry_and_payloads(self):
        field = Board.load(SRC / "inlet_vision/config/board.yaml")
        sim = Board.load(SRC / "inlet_bringup/config/board.yaml")
        self.assertEqual(field, sim)
        for key in "UDLR":
            self.assertEqual(field.payload(key), "FI675-" + key)
            self.assertEqual(field.payload(key), sim.payload(key))
        route = read_yaml(SRC / "inlet_mission/config/waypoints.yaml")
        self.assertEqual(route["frame_id"], "map")
        self.assertEqual(route["waypoints"], [[0., 0., 1.9], [1.5, 0., 1.9], [1.41, 2., 1.9]])
