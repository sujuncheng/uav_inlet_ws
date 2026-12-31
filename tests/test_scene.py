import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from inlet_vision.board import Board
from inlet_vision.config import read_yaml
from inlet_vision.decode import detect
from inlet_vision.geometry import estimate
from inlet_vision.overlay import draw
from inlet_vision.synthetic import Station

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "tools")]
import scene
from bench_camera import level_camera, load_target, sim_camera, sim_target_pose
from check_view import check as check_view


class CameraSceneTest(unittest.TestCase):
    def setUp(self):
        self.board = Board.load(scene.BRINGUP / "config/board.yaml")
        self.textures = scene.BRINGUP / "models/inlet_labels/materials/textures"
        self.config = read_yaml(scene.BRINGUP / "config/simulation.yaml")
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        # Reference-geometry assertions must not depend on the operator's local setup.
        local = patch("inlet_vision.config_paths.LOCAL", self.root / "local")
        local.start()
        self.addCleanup(local.stop)

    def test_separate_textures_and_metric_placements(self):
        for selection in ("UDLR", "ULR", "UD"):
            folder = self.root / selection
            scene.label_model(folder, self.board, selection)
            model = folder / "models/inlet_labels"
            sdf = ET.parse(model / "model.sdf")
            visuals = sdf.findall(".//visual")
            self.assertEqual([v.attrib["name"] for v in visuals], ["qr_"+d for d in selection])
            self.assertFalse(sdf.findall(".//collision"))
            material = (model / "materials/scripts/inlet.material").read_text()
            for vis in visuals:
                key = vis.attrib["name"][-1]
                nom = self.board.centers[key]
                pose = [float(x) for x in vis.findtext("pose").split()]
                np.testing.assert_allclose(pose, [nom.real, nom.imag, 0, 0, 0, 0])
                np.testing.assert_allclose([float(x) for x in vis.findtext(".//scale").split()],
                                           [self.board.paper_m, self.board.paper_m, 1])
                mat = vis.findtext("material/script/name")
                self.assertIn("texture "+key+".png", material.split("material "+mat)[1].split("material ")[0])
                texture = model / "materials/textures" / (key + ".png")
                self.assertEqual(texture.read_bytes(), (self.textures / texture.name).read_bytes())
                self.assertEqual(detect(cv2.imread(str(texture)))[0][0], self.board.payload(key))
        with self.assertRaises(ValueError):
            scene.label_model(self.root, self.board, "UUD")

    def test_px4_downward_assembly_and_model_isolation(self):
        base = Path(os.getenv("PX4_ROOT", Path.home() / "PX4-Autopilot"))
        models = base / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
        if not (models / "iris_downward_depth_camera").is_dir():
            self.skipTest("PX4 not installed on this offline machine")
        original = [models / (name + "/" + name + ".sdf")
                    for name in ("iris_downward_depth_camera", "depth_camera", "iris_vision")]
        before = [p.read_bytes() for p in original]
        for vehicle in ("iris", "iris_vision"):
            run = self.root / vehicle
            run.mkdir()
            auto_start = scene.prepare(run, models, vehicle, "UDLR")
            airframe = ET.parse(run / "iris_downward_depth_camera.sdf")
            self.assertEqual(airframe.findtext("model/joint/child"), "depth_camera::link")
            self.assertEqual(airframe.findtext("model/joint/parent"), "iris::base_link")
            self.assertEqual(vehicle == "iris_vision",
                             airframe.find(".//plugin[@filename='libgazebo_vision_plugin.so']") is not None)
            cfg = self.config["camera"]
            sensor = ET.parse(run / "models/depth_camera/depth_camera.sdf").find(".//sensor[@type='depth']")
            plugin = sensor.find("plugin[@filename='libgazebo_ros_openni_kinect.so']")
            self.assertAlmostEqual(float(sensor.findtext("update_rate")), cfg["fps"])
            self.assertEqual(plugin.findtext("updateRate"), "0")
            self.assertEqual(plugin.findtext("frameName"), "camera_optical_frame")
            self.assertEqual(plugin.findtext("robotNamespace"), "/iris")
            self.assertEqual(plugin.findtext("imageTopicName"), "rgb/image_raw")
            self.assertEqual(plugin.findtext("cameraInfoTopicName"), "rgb/camera_info")
            fov = float(sensor.findtext("camera/horizontal_fov"))
            self.assertAlmostEqual(cfg["width"]/(2*math.tan(fov/2)), cfg["focal_px"])
            pose = ET.parse(run / "station.world").findtext("world/include[name='inlet_labels']/pose")
            values = [float(n) for n in pose.split()]
            site = self.config["station"]
            x, y, height = site["center_m"]
            np.testing.assert_allclose(values[:3], [x, y, height + site["label_lift_m"]])
            self.assertAlmostEqual(math.degrees(values[5]), site["yaw_deg"])
            original_mission = read_yaml(ROOT / "src/inlet_mission/config/mission.yaml")
            expected = dict(original_mission, station=self.board.station, physical_verified=False)
            self.assertEqual(read_yaml(run / "mission.yaml"), expected)
            self.assertIs(auto_start, expected.get("sim_auto_start", True))
        self.assertEqual(before, [p.read_bytes() for p in original])

    def test_forward_then_left_to_fi675(self):
        route = read_yaml(scene.BRINGUP / "config/waypoints.yaml")
        self.assertEqual(route["frame_id"], "map")
        self.assertEqual(route["waypoints"], [[0., 0., 1.9], [2., 0., 1.9], [1.892, 2., 1.9]])
        x, y, height = self.config["station"]["center_m"]
        np.testing.assert_allclose([x, y], np.add(route["waypoints"][-1][:2], self.config["camera"]["position_flu_m"][:2]))
        self.assertAlmostEqual(route["waypoints"][-1][2] - height, 1.5)
        self.assertEqual(self.board.station, "FI675")
        self.assertAlmostEqual(self.board.symbol_size_m, .126)
        self.assertAlmostEqual(self.board.paper_m, .174)
        for c in self.board.centers.values():
            for d in (abs(c.real), abs(c.imag)):
                self.assertAlmostEqual(d - self.board.paper_m/2 - .125, .018)
                self.assertGreater(.3357 - d - self.board.paper_m/2, .018)
        center, angle = sim_target_pose()
        np.testing.assert_allclose(center, [.108, 0., -1.499])
        self.assertAlmostEqual(angle, self.config["station"]["yaw_deg"])

    def test_must_fit_four_only_before_lock(self):
        board, settings = load_target(True, None, None)
        self.assertEqual(settings.station, self.board.station)
        self.assertFalse(settings.physical_verified)
        center, yaw = sim_target_pose()
        a = settings.approach
        count, side, margin = check_view(board, *sim_camera(), -center[2],
                                         math.radians(yaw), .15, target_xy=center[:2])
        self.assertEqual(count, 4)
        self.assertGreaterEqual(side, board.min_side_px)
        self.assertGreater(margin, 0)
        shifted, _, _ = check_view(board, *sim_camera(), -center[2], math.radians(yaw),
                                   .15, target_xy=[-.2, 0.])
        self.assertLess(shifted, count)
        count, _, margin = check_view(board, *sim_camera(), a.handoff_height_m, 0., 0.)
        self.assertLess(count, 4)
        self.assertLess(margin, 0)

    def test_raised_platform_contacts_and_detail(self):
        def vector(node, tag):
            return np.fromstring(node.findtext(tag), sep=" ")

        site = self.config["station"]
        self.assertEqual(site["center_m"], [2., 2., .4])
        for x, y, height in (site["center_m"], [-1., 1., .52]):
            root = scene.station_world(dict(site, center_m=[x, y, height]))
            platform = root.find("world/model[@name='inlet_platform']")
            self.assertEqual(platform.findtext("static"), "true")
            origin = vector(platform, "pose")
            np.testing.assert_allclose(origin, [x, y, height, 0, 0, math.radians(site["yaw_deg"])])
            self.assertEqual(len(platform.findall(".//collision")), 1)
            for part, offset in [("collision[@name='cabinet_contact']", 0.), ("visual[@name='base']", .002)]:
                box = platform.find("link/" + part)
                np.testing.assert_allclose(vector(box, "geometry/box/size"), [.675, .675, height - offset])
                np.testing.assert_allclose(vector(box, "pose"), [0, 0, -(height + offset)/2, 0, 0, 0])
            lid = platform.find("link/visual[@name='landing_surface']")
            np.testing.assert_allclose(vector(lid, "geometry/box/size"), [.6714, .671576, .002])
            self.assertAlmostEqual(vector(lid, "pose")[2], -.001)
            self.assertIsNotNone(root.find("world/model[@name='ground']/link/collision/geometry/plane"))
            labels = root.find("world/include[name='inlet_labels']")
            np.testing.assert_allclose(vector(labels, "pose") - origin, [0, 0, site["label_lift_m"], 0, 0, 0])
            self.assertEqual(platform.findtext("link/visual[@name='mouth']/geometry/cylinder/radius"), "0.04")
            for name, pos, dims in [
                    ("left", [0, .252782], [.25, .018]), ("right", [0, -.252782], [.25, .018]),
                    ("front", [.201775, 0], [.018, .25]), ("rear", [-.201775, 0], [.018, .25])]:
                bar = platform.find("link/visual[@name='bar_" + name + "']")
                np.testing.assert_allclose(vector(bar, "pose")[:3], [*pos, .030457])
                np.testing.assert_allclose(vector(bar, "geometry/box/size"), [*dims, .01])
                slot = platform.find("link/visual[@name='slot_" + name + "']")
                np.testing.assert_allclose(sorted(vector(slot, "geometry/box/size")[:2]), [.005, .2])
        for change in (dict(center_m=[0, 0, 0]), dict(label_lift_m=0.), dict(yaw_deg=float("nan"))):
            with self.assertRaises(ValueError):
                scene.station_world(dict(site, **change))

    def test_overlay_keeps_raw_image_and_camera_geometry(self):
        camera = level_camera(*sim_camera())
        site = Station(self.board, self.textures)
        center = np.asarray([0.14, -0.095, -1.0])
        image = cv2.cvtColor(site.render(camera, center, math.radians(12)), cv2.COLOR_GRAY2BGR)
        original = image.copy()
        detections = detect(image, self.board)
        fix = estimate(self.board, camera, detections)
        self.assertEqual(fix.mask, 15)
        np.testing.assert_allclose(fix.center, center, atol=.005)
        debug = draw(image, self.board, camera, detections, fix, "", "TRACK")
        self.assertEqual(debug.shape, image.shape)
        self.assertFalse(np.shares_memory(image, debug))
        self.assertTrue(np.array_equal(image, original))
        self.assertGreater(np.count_nonzero(debug != original), 100)
        invalid = draw(image, self.board, camera, [], None, "only 0 code(s)", "VISUAL")
        self.assertFalse(np.array_equal(invalid, debug))
