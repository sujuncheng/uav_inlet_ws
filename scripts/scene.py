#!/usr/bin/env python3
"""Build a run-local Gazebo Classic scene. Neither PX4 nor the source PNGs are edited."""
from pathlib import Path
import argparse
import math
import shutil
import sys
import xml.etree.ElementTree as ET

import cv2
import yaml

SRC = Path(__file__).resolve().parents[1] / "src"
BRINGUP, VISION = SRC / "inlet_bringup", SRC / "inlet_vision"
sys.path[:0] = [str(VISION / "src"), str(SRC / "inlet_mission/src")]
from inlet_mission.settings import Route, Settings, servo_profile  # noqa: E402
from inlet_vision.board import Board, DIRECTIONS  # noqa: E402
from inlet_vision.config import number, read_yaml  # noqa: E402
from inlet_vision.config_paths import config_path  # noqa: E402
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
    root = ET.Element("sdf", version="1.6")
    model = ET.SubElement(root, "model", name="inlet_labels")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="plate")
    for key, center in board.centers.items():
        source = dest / (key + ".png")
        raster = cv2.imread(str(source), cv2.IMREAD_GRAYSCALE)
        if raster is None or [v for v, _ in detect(raster)] != [board.payload(key)]:
            raise ValueError("Texture and board.yaml disagree. Regenerate " + source.name)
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


def station_world(site):
    """The platform frame is at the mouth. The cabinet spans from the ground to that frame."""
    x, y, height = site["center_m"]
    angle = math.radians(site["yaw_deg"])
    lift = site["label_lift_m"]
    if not all(map(math.isfinite, (x, y, angle))) or not 0.0005 <= lift <= 0.005:
        raise ValueError("Invalid station pose or label clearance")
    root = ET.parse(BRINGUP / "worlds/station.world").getroot()
    platform = root.find("world/model[@name='inlet_platform']")
    platform.find("pose").text = numbers([x, y, height, 0, 0, angle])
    # Keep the collision box, rendered cabinet and printed surface together on height changes.
    contact = platform.find("link/collision[@name='cabinet_contact']")
    body = platform.find("link/visual[@name='base']")
    lid = platform.find("link/visual[@name='landing_surface']")
    lid_thickness = float(lid.findtext("geometry/box/size").split()[2])
    number(height, "station height", lower=lid_thickness)
    width, depth, _ = map(float, contact.findtext("geometry/box/size").split())
    for part, inset in ((contact, 0.), (body, lid_thickness)):
        part.find("geometry/box/size").text = numbers([width, depth, height - inset])
        part.find("pose").text = numbers([0, 0, -(height + inset) / 2, 0, 0, 0])
    labels = root.find("world/include[name='inlet_labels']/pose")
    labels.text = numbers([x, y, height + lift, 0, 0, angle])
    return root


def prepare(run, models, vehicle, visible, *, edge=False, test_offboard=False):
    # A recording may wait for the start signal for a long time. Keep the
    # scene, ROS parameters, mission and acceptance checks on one snapshot.
    for name in ("simulation.yaml", "board.yaml", "waypoints.yaml", "mission.yaml"):
        source = config_path(name, sim=True)
        print("[SITL] %s <- %s" % (name, source), file=sys.stderr)
        shutil.copyfile(source, run / name)
    cfg = read_yaml(run / "simulation.yaml")
    if edge:
        # FOV regression. Move the entire stationary cabinet in this snapshot only.
        # All four labels remain present, some start outside the camera view.
        cfg["station"]["center_m"][0] -= 0.30
        # At the new, higher approach the whole board remains in view. Narrow
        # the fixture camera only for this regression to clip the far corner.
        cfg["camera"]["focal_px"] *= 1.17
        (run / "simulation.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf8")
    board = Board.load(run / "board.yaml")
    camera_model(run, models, vehicle, cfg["camera"])
    label_model(run, board, visible)
    write(station_world(cfg["station"]), run / "station.world")

    # Use the simulated board for this run without enabling the physical entry point.
    path = run / "mission.yaml"
    mission = read_yaml(path)
    mission.update(station=board.station, physical_verified=False)
    if test_offboard:
        mission["autoland"] = False
    path.write_text(yaml.safe_dump(mission, sort_keys=False), encoding="utf8")
    # Read the exact run snapshot and reject invalid flags before launching the controller.
    settings = Settings.load(path)
    if settings.release_enabled:
        (run / "servo.yaml").write_text(yaml.safe_dump(servo_profile(sim=True), sort_keys=False), encoding="utf8")
    return settings.sim_auto_start


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("models", type=Path)
    parser.add_argument("vehicle")
    parser.add_argument("visible")
    parser.add_argument("--edge", action="store_true")
    parser.add_argument("--test-offboard", action="store_true")
    args = parser.parse_args()
    auto = prepare(args.directory, args.models, args.vehicle, args.visible, edge=args.edge,
                   test_offboard=args.test_offboard)
    # sim_session.sh has sourced the base workspace here. Validate the same
    # snapshot as the task before starting PX4, including for a manual start.
    Route.load(args.directory / "waypoints.yaml")
    print("true" if auto else "false")
