#!/usr/bin/env python3
"""Build a run-local Gazebo Classic scene. Neither PX4 nor the source PNGs are edited."""
from pathlib import Path
import argparse
import math
import shutil
import sys
import xml.etree.ElementTree as ET

import cv2

SRC = Path(__file__).resolve().parents[1] / "src"
BRINGUP, VISION = SRC / "inlet_bringup", SRC / "inlet_vision"
sys.path.insert(0, str(VISION / "src"))
from inlet_vision.board import Board, DIRECTIONS  # noqa: E402
from inlet_vision.config import read_yaml  # noqa: E402
from inlet_vision.decode import detect  # noqa: E402


def numbers(values):
    return " ".join("%.13g" % v for v in values)


def write(node, path):
    ET.ElementTree(node).write(str(path), encoding="utf-8", xml_declaration=True)


def px4_sdf(path):
    text = path.read_text(encoding="utf8")
    return ET.fromstring(text[text.index("<sdf"):])


def camera_model(run, models, vehicle, camera):
    # Use the physical camera assembly and joint from PX4's downward-looking variant.
    airframe = px4_sdf(models / "iris_downward_depth_camera/iris_downward_depth_camera.sdf")
    mount = airframe.find("model/include[uri='model://depth_camera']/pose")
    if mount is None or airframe.find("model/joint/child").text != "depth_camera::link":
        raise ValueError("Unexpected PX4 downward camera mount")
    xyz = camera["position_flu_m"]
    mount.text = numbers([*xyz, 0, math.pi / 2, 0])
    if vehicle == "iris_vision":
        plugin = px4_sdf(models / "iris_vision/iris_vision.sdf").find(
            "model/plugin[@filename='libgazebo_vision_plugin.so']")
        if plugin is None:
            raise ValueError("Missing PX4 visual odometry plugin")
        airframe.find("model").append(plugin)
    elif vehicle != "iris":
        raise ValueError("Unsupported PX4 airframe")
    write(airframe, run / "iris_downward_depth_camera.sdf")
    (run / "mount.txt").write_text(numbers([*xyz, 0, math.sqrt(.5), 0, math.sqrt(.5)]) + "\n")

    source = models / "depth_camera"
    root = px4_sdf(source / "depth_camera.sdf")
    sensor = root.find("model/link/sensor[@type='depth']")
    plugin = sensor.find("plugin[@filename='libgazebo_ros_openni_kinect.so']")
    if plugin is None:
        raise ValueError("Missing Gazebo ROS OpenNI plugin")
    width, height, focal = camera["width"], camera["height"], camera["focal_px"]
    if not (isinstance(width, int) and isinstance(height, int) and 0 < focal
            and min(width, height) >= 128 and 1 <= camera["fps"] <= 60):
        raise ValueError("Invalid SITL sensor profile")
    sensor.find("update_rate").text = str(camera["fps"])
    sensor.find("camera/image/width").text = str(width)
    sensor.find("camera/image/height").text = str(height)
    sensor.find("camera/horizontal_fov").text = str(2 * math.atan(width / (2 * focal)))
    # Only the sensor clock gates RGB and CameraInfo. A second throttle drops matching pairs.
    plugin.find("updateRate").text = "0"
    plugin.find("frameName").text = "camera_optical_frame"
    plugin.find("robotNamespace").text = "/iris"
    dest = run / "models/depth_camera"
    dest.mkdir(parents=True)
    shutil.copyfile(source / "model.config", dest / "model.config")
    write(root, dest / "depth_camera.sdf")


def label_model(run, board, visible):
    if (not visible or len(set(visible)) != len(visible)
            or not set(visible).issubset(set(DIRECTIONS))):
        raise ValueError("visible must select distinct U, D, L, R")
    folder = run / "models/inlet_labels"
    shutil.copytree(BRINGUP / "models/inlet_labels", folder)
    dest = folder / "materials/textures"
    dest.mkdir(exist_ok=True)
    root = ET.Element("sdf", version="1.6")
    model = ET.SubElement(root, "model", name="inlet_labels")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="plate")
    for key, center in board.centers.items():
        source = VISION / "markers" / (key + ".png")
        raster = cv2.imread(str(source), cv2.IMREAD_GRAYSCALE)
        if raster is None or [v for v, _ in detect(raster)] != [board.payload(key)]:
            raise ValueError("Texture and board.yaml disagree. Regenerate " + source.name)
        shutil.copyfile(source, dest / source.name)
        if key not in visible:
            continue
        visual = ET.SubElement(link, "visual", name="qr_" + key)
        ET.SubElement(visual, "pose").text = numbers([center.real, center.imag, 0, 0, 0, 0])
        ET.SubElement(visual, "cast_shadows").text = "false"
        mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = "model://inlet_labels/meshes/tile.dae"
        ET.SubElement(mesh, "scale").text = numbers([board.paper_m, board.paper_m, 1])
        script = ET.SubElement(ET.SubElement(visual, "material"), "script")
        for part in ("scripts", "textures"):
            ET.SubElement(script, "uri").text = "model://inlet_labels/materials/" + part
        ET.SubElement(script, "name").text = "Inlet/QR_" + key
    write(root, folder / "model.sdf")


def prepare(run, models, vehicle, visible):
    cfg = read_yaml(BRINGUP / "config/simulation.yaml")
    board = Board.load(VISION / "config/board.yaml")
    camera_model(run, models, vehicle, cfg["camera"])
    label_model(run, board, visible)
    site = cfg["station"]
    x, y, z = site["center_m"]
    angle = math.radians(site["yaw_deg"])
    if not 0.0035 <= z <= 0.008:
        raise ValueError("Marking height must clear the plate on the flat Gazebo deck")
    root = ET.parse(BRINGUP / "worlds/station.world").getroot()
    root.find("world/include[name='inlet_labels']/pose").text = numbers([x, y, z, 0, 0, angle])
    root.find("world/model[@name='inlet_platform']/pose").text = numbers([x, y, 0, 0, 0, angle])
    write(root, run / "station.world")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("models", type=Path)
    parser.add_argument("vehicle")
    parser.add_argument("visible")
    args = parser.parse_args()
    prepare(args.directory, args.models, args.vehicle, args.visible)
