import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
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
from bench_camera import level_camera, sim_camera


class CameraSceneTest(unittest.TestCase):
    def setUp(self):
        self.board = Board.load(scene.VISION / "config/board.yaml")
        self.config = read_yaml(scene.BRINGUP / "config/simulation.yaml")
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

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
                self.assertEqual(texture.read_bytes(), (scene.VISION / "markers" / texture.name).read_bytes())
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
            scene.prepare(run, models, vehicle, "UDLR")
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
            np.testing.assert_allclose(values[:3], self.config["station"]["center_m"])
            self.assertAlmostEqual(math.degrees(values[5]), self.config["station"]["yaw_deg"])
        self.assertEqual(before, [p.read_bytes() for p in original])

    def test_overlay_keeps_raw_image_and_camera_geometry(self):
        camera = level_camera(*sim_camera())
        site = Station(self.board, scene.VISION / "markers")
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
