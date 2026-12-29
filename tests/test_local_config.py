"""Exercise resolution without touching the user's configuration or hardware."""
import contextlib
import io
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import yaml

from inlet_vision import config_paths as paths
from inlet_vision.config import read_yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "tools"), str(ROOT)]
import scene
import launch_sensors
import vision_bench
from bench_camera import load_target, read_camera, sim_camera, sim_target_pose


class LocalConfigTest(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory(prefix="inlet config ")
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.local = self.root / "config/local"
        local = patch.object(paths, "LOCAL", self.local)
        local.start()
        self.addCleanup(local.stop)

    def write(self, name, data):
        path = self.local / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump(data), encoding="utf8")
        return path

    def test_script_creates_and_replenishes_only_missing_files(self):
        script = self.root / "init_local_config.sh"
        shutil.copyfile(ROOT / script.name, script)
        module = Path(paths.__file__)
        dest = self.root / module.relative_to(ROOT)
        dest.parent.mkdir(parents=True)
        shutil.copyfile(module, dest)
        templates = set((ROOT / "src").glob("inlet_*/config/*.yaml"))
        self.assertEqual(templates, {paths.template(key) for key in paths.PACKAGES})
        for source in templates:
            copied = self.root / source.relative_to(ROOT)
            copied.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, copied)

        def run(*args):
            return subprocess.check_output(["bash", str(script), *args], cwd="/", text=True)

        self.assertIn("inlet_mission/config/mission.yaml", run("--show"))
        self.assertFalse(self.local.exists())
        run()
        self.assertFalse((self.local / "camera.yaml").exists())
        self.assertNotIn("mount_xyz_q", read_yaml(self.local / "sensors.yaml"))
        for key in paths.PACKAGES:
            self.assertEqual((self.local / key).read_bytes(), paths.template(key).read_bytes())
        custom = self.write("mission.yaml", {"custom": True})
        other = self.write("FI675/mission.yaml", {"old": True})
        (self.local / "sim/board.yaml").unlink()
        self.assertIn("inlet_bringup/config/board.yaml", run("--show"))
        run()
        self.assertEqual(read_yaml(custom), {"custom": True})
        self.assertEqual(read_yaml(other), {"old": True})
        self.assertEqual((self.local / "sim/board.yaml").read_bytes(),
                         paths.template("sim/board.yaml").read_bytes())

    def test_partial_overrides_explicit_paths_and_invalid_files(self):
        self.assertEqual(paths.config_path("waypoints.yaml"), paths.template("waypoints.yaml"))
        real = self.write("waypoints.yaml", {"waypoints": [[1, 2, 3]]})
        self.assertEqual(paths.config_path("waypoints.yaml"), real)
        self.assertEqual(paths.config_path("waypoints.yaml", sim=True),
                         paths.template("sim/waypoints.yaml"))
        self.assertEqual(paths.config_path("waypoints.yaml", explicit=self.root / "missing.yaml"),
                         self.root / "missing.yaml")
        bad = self.local / "board.yaml"
        bad.write_text("station: FI675\nstation: FI675\n")
        with self.assertRaisesRegex(ValueError, "duplicate"):
            load_target(False, None, None)
        sim, _ = load_target(True, None, None)
        field, _ = load_target(False, paths.template("board.yaml"), None)
        self.assertEqual((sim.station, sim.symbol_size_m), ("FI675", .0525))
        self.assertEqual((field.station, field.symbol_size_m), ("FI675", .050))
        bad.unlink()
        bad.symlink_to("missing.yaml")
        with self.assertRaises(ValueError):
            paths.config_path("board.yaml")

    def test_bench_fi675_flag_always_uses_physical_geometry(self):
        board = self.write("board.yaml", read_yaml(paths.template("board.yaml")))
        self.write("sim/board.yaml", read_yaml(paths.template("sim/board.yaml")))
        marker = ROOT / "src/inlet_vision/markers/U.png"
        for flags in ([], ["--fi675"]):
            out = io.StringIO()
            argv = ["vision_bench.py", "--photo", str(marker), "--headless", *flags]
            with patch.object(sys, "argv", argv), contextlib.redirect_stdout(out):
                vision_bench.main()
            self.assertIn(f"码板 {board} 站号 FI675", out.getvalue())
            self.assertIn("QR 1/4   U", out.getvalue())

    def test_scene_tools_and_snapshot_share_the_same_selection(self):
        cfg = read_yaml(paths.template("simulation.yaml"))
        cfg["station"].update(center_m=[1., 1., .5], yaw_deg=7.)
        cfg["camera"]["width"] = 1920
        self.write("simulation.yaml", cfg)
        self.write("sim/waypoints.yaml", {"waypoints": [[1., 1., 1.2]]})
        board = read_yaml(paths.template("sim/board.yaml"))
        board.update(radius_lr_m=.09)
        self.write("sim/board.yaml", board)
        mission = read_yaml(paths.template("mission.yaml"))
        mission.update(sim_auto_start=False, physical_verified=True)
        mission["release"]["post_disarm_delay_s"] = 9.
        self.write("mission.yaml", mission)
        self.assertEqual(sim_camera()[0][0][0], 1920)
        center, yaw = sim_target_pose()
        self.assertAlmostEqual(center[2], -.699)
        self.assertEqual(yaw, 7.)
        self.assertEqual(load_target(True, None, None)[0].radius_lr_m, .09)
        self.assertEqual(load_target(False, None, None)[1].release.post_disarm_delay_s, 9.)
        run = self.root / "session"
        run.mkdir()
        with patch.object(scene, "camera_model"), contextlib.redirect_stderr(io.StringIO()):
            self.assertFalse(scene.prepare(run, None, "iris", "UDLR"))
        snapshot = read_yaml(run / "mission.yaml")
        self.assertFalse(snapshot["physical_verified"])
        self.assertEqual(snapshot["station"], "FI675")
        self.assertEqual(read_yaml(self.local / "mission.yaml"), mission)
        for key in ("simulation.yaml", "board.yaml", "waypoints.yaml"):
            live = paths.config_path(key, sim=True)
            before = live.read_bytes()
            live.write_text("changed: true\n")
            archived = paths.config_path(key, sim=True, snapshot=run)
            self.assertEqual(archived.read_bytes(), before)

    def airframe(self, name="test airframe"):
        vehicle = self.root / name
        camera = vehicle / "camera"
        camera.mkdir(parents=True)
        intrinsics, mount = sim_camera()
        (w, h), k, d, model = intrinsics
        self.write(camera / "camera.yaml", dict(width=w, height=h, image_topic="/down/raw",
                   info_topic="/down/info", frame_id="down_optical", device_id=2, fps=20,
                   calibration_file="auto", extrinsics_file="auto"))
        self.write(camera / "intrinsics.yaml", {
            "image_width": w, "image_height": h, "distortion_model": model,
            "camera_matrix": {"data": k.flatten().tolist()},
            "distortion_coefficients": {"data": d},
            "rectification_matrix": {"data": [1., 0., 0., 0., 1., 0., 0., 0., 1.]},
            "projection_matrix": {"data": [1000., 0., 800., 0., 0., 1000., 600., 0., 0., 0., 1., 0.]}})
        self.write(camera / "extrinsics.yaml", dict(mount_xyz_q=mount))
        self.write("sensors.yaml", dict(vehicle=str(vehicle), servo=False, port="/dev/ttyTEST", baud=57600))
        return camera

    def check(self, *switch, error=None):
        out, err = io.StringIO(), io.StringIO()
        with patch.object(sys, "argv", ["launch_sensors.py", "--check", *map(str, switch)]), \
                patch("os.execvp") as launch, contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            if error is None:
                launch_sensors.main()
            else:
                with self.assertRaises(SystemExit) as stopped:
                    launch_sensors.main()
                self.assertEqual(stopped.exception.code, 2)
                self.assertIn(error, err.getvalue())
        launch.assert_not_called()
        return shlex.split(out.getvalue().splitlines()[-1]) if error is None else out.getvalue()

    def test_detector_only_does_not_reopen_camera_or_servo(self):
        self.airframe()
        cmd = self.check("--vision-only")
        self.assertEqual(cmd[:3], ["roslaunch", "inlet_bringup", "vision.launch"])
        self.assertIn("image:=/down/raw", cmd)
        self.assertIn("info:=/down/info", cmd)
        self.assertIn("optical_frame:=down_optical", cmd)
        self.assertFalse(any(arg.startswith(("vehicle:=", "servo:=", "port:=")) for arg in cmd))
        self.check("--vision-only", "--servo", error="--vision-only")
        self.check("--vision-only", "--camera-only", error="--camera-only")

    def test_base_profile_is_the_only_runtime_camera_source(self):
        self.check(error="--vehicle")
        camera = self.airframe()
        self.write("camera.yaml", {"camera_matrix": {"data": []}})
        old = read_yaml(self.local / "sensors.yaml")
        old.update(mount_xyz_q=[0]*7, fps=1, device_id=99, raw_size=[50, 42])
        self.write("sensors.yaml", old)
        cmd = self.check()
        self.assertIn("vehicle:=" + str(camera.parent), cmd)
        self.assertIn("image:=/down/raw", cmd)
        self.assertIn("info:=/down/info", cmd)
        self.assertIn("optical_frame:=down_optical", cmd)
        self.assertIn("servo:=false", cmd)
        self.assertFalse(any(p.startswith(("fps:=", "device_id:=", "mount_xyz_q:=", "calibration_file:=",
                                           "width:=", "height:=", "port:=")) for p in cmd))
        self.assertIn("port:=/dev/ttyTEST", self.check("--servo"))
        self.write("sensors.yaml", dict(old, servo=True))
        self.assertIn("servo:=true", self.check())
        self.assertIn("servo:=false", self.check("--no-servo"))
        self.assertNotIn("port:=/dev/ttyTEST", self.check("--no-servo"))
        self.check("--size", "640", "480", error="--size")

    def test_vehicle_selector_never_borrows_another_profile(self):
        first = self.airframe("first")
        second = self.airframe("second")
        self.assertIn("vehicle:=" + str(first.parent), self.check("--vehicle", first.parent))
        with patch("bench_camera.base_workspace", return_value=self.root):
            self.assertIn("vehicle:=" + str(first.parent), self.check("--vehicle", "first"))
        self.check("--vehicle", self.root / "absent", error="camera.yaml")
        (first / "intrinsics.yaml").unlink()
        self.check("--vehicle", first.parent, error="intrinsics.yaml")
        self.assertIn("vehicle:=" + str(second.parent), self.check())
        other = self.write("other.yaml", dict(vehicle=str(first.parent), servo=False))
        self.check("--sensors", other, error="intrinsics.yaml")

    def test_paths_and_calibration_checks_match_the_driver(self):
        camera = self.airframe()
        source = camera / "camera.yaml"
        cfg = read_yaml(source)
        (camera / "intrinsics.yaml").rename(camera / "measured.yaml")
        (camera / "extrinsics.yaml").rename(camera / "pose.yaml")
        self.write(source, dict(cfg, calibration_file="measured.yaml", extrinsics_file=str(camera / "pose.yaml")))
        self.assertIn("servo:=false", self.check())
        with contextlib.redirect_stdout(io.StringIO()):
            data, pose = read_camera()
            self.assertEqual(data[0], (1600, 1200))
            self.assertAlmostEqual(pose[0], .108)
        cfg = read_yaml(source)
        for bad, reason in [({"calibration_file": ""}, "intrinsics.yaml"),
                            ({"calibration_file": "missing.yaml"}, "missing.yaml"),
                            ({"extrinsics_file": ""}, "mount_xyz_q"),
                            ({"publish_tf": False}, "publish_tf"),
                            ({"width": 1920}, "分辨率"), ({"info_topic": "/down/raw"}, "重名")]:
            self.write(source, dict(cfg, **bad))
            self.check(error=reason)
        self.write(source, cfg)
        self.write(camera / "pose.yaml", {"mount_xyz_q": [-.05, 0, 0, 0, 0, 0, 0]})
        self.check(error="单位四元数")
        self.write(camera / "pose.yaml", {"mount_xyz_q": [0, 0, 0, 0, 0, 0, 1]})
        self.check(error="downward")
        self.write(camera / "pose.yaml", {"mount_xyz_q": []})
        self.check(error="mount_xyz_q")
        calib = read_yaml(camera / "measured.yaml")
        calib["camera_matrix"]["data"] = []
        self.write(camera / "measured.yaml", calib)
        self.check(error="camera_matrix")

    def test_raw_only_does_not_require_or_enable_calibration_board_or_servo(self):
        camera = self.airframe()
        self.write(camera / "intrinsics.yaml", {"camera_matrix": {"data": []}})
        self.write(camera / "extrinsics.yaml", {"mount_xyz_q": [0]*7})
        self.write("sensors.yaml", dict(vehicle=str(camera.parent), servo=True, port="/dev/ttyTEST", baud=57600))
        (self.local / "board.yaml").symlink_to("nonexistent.yaml")
        cmd = self.check("--camera-only", "--size", "1280", "720")
        self.assertEqual(cmd, ["roslaunch", "uav_cam", "camera.launch",
                               "config_file:=" + str(camera / "camera.yaml"), "raw_only:=true",
                               "width:=1280", "height:=720"])
        self.assertFalse(any(t.startswith("width:=") for t in self.check("--camera-only")))
        self.check("--camera-only", "--size", "0", "720", error="正整数")
        self.check("--camera-only", "--servo", error="不能")
        self.check("--camera-only", "--board", "other.yaml", error="不能")
        self.check("--camera-only", "--vehicle", self.root / "absent", error="camera.yaml")
        with patch.object(sys, "argv", ["launch_sensors.py", "--camera-only"]), \
                patch("os.execvp") as launch, contextlib.redirect_stdout(io.StringIO()):
            launch_sensors.main()
        launch.assert_called_once_with("roslaunch", cmd[:-2])
