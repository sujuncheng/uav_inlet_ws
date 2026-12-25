"""ROS-free calibration reader for the level-body inspection tools."""
from dataclasses import replace
import math
from pathlib import Path

import numpy as np

from inlet_mission.settings import Settings
from inlet_vision.board import Board
from inlet_vision.config import read_yaml
from inlet_vision.geometry import Camera, rotation


SRC = Path(__file__).resolve().parents[1] / "src"
SIM = SRC / "inlet_bringup"


def load_target(sim, board_path, config_path):
    """Select SITL assets only for --sim. Explicit mission files keep their station ID."""
    board_dir = SIM if sim else SRC / "inlet_vision"
    board = Board.load(board_path or board_dir / "config/board.yaml")
    settings = Settings.load(config_path or SRC / "inlet_mission/config/mission.yaml")
    if sim and config_path is None:
        settings = replace(settings, station=board.station, physical_verified=False)
    return board, settings


def sim_target_pose():
    """Nominal marker centre and U direction in the level vehicle frame at the final goal."""
    site = read_yaml(SIM / "config/simulation.yaml")["station"]
    points = read_yaml(SIM / "config/waypoints.yaml")["waypoints"]
    yaw = next((p[3] for p in reversed(points) if len(p) == 4), 0.)
    heading = math.radians(yaw)
    dx, dy, dz = np.subtract(site["center_m"], points[-1][:3])
    offset = complex(dx, dy) * np.exp(-1j * heading)
    return np.array([offset.real, offset.imag, dz + site["label_lift_m"]]), site["yaw_deg"] - yaw


def read_camera(calibration, mount):
    """Check fields used by uav_cam, including R and P which raw estimation does not use."""
    if mount is None or len(mount) != 7:
        raise ValueError("需提供与 uav_cam 相同的 --mount x y z qx qy qz qw")
    cfg = read_yaml(calibration)
    size = (cfg["image_width"], cfg["image_height"])
    if any(type(n) is not int or n <= 0 for n in size):
        raise ValueError("无效的标定分辨率")
    data = {}
    for key, expected in (("camera_matrix", 9), ("distortion_coefficients", None),
                          ("rectification_matrix", 9), ("projection_matrix", 12)):
        values = np.asarray(cfg[key]["data"], dtype=float)
        if (values.ndim != 1 or not np.isfinite(values).all()
                or (expected is not None and len(values) != expected)):
            raise ValueError("无效的相机标定字段 " + key)
        data[key] = values
    return (size, data["camera_matrix"], data["distortion_coefficients"],
            cfg["distortion_model"]), mount


def sim_camera():
    cfg = read_yaml(SIM / "config/simulation.yaml")["camera"]
    w, h, f = cfg["width"], cfg["height"], cfg["focal_px"]
    k = np.array([[f, 0., (w+1)/2], [0., f, (h+1)/2], [0., 0., 1.]])
    q = math.sqrt(0.5)
    return ((w, h), k, [0.] * 5, "plumb_bob"), [*cfg["position_flu_m"], 0., q, 0., q]


def level_camera(intrinsics, mount, height=0.):
    attitude = rotation(mount[3:]) @ rotation([-0.5, 0.5, -0.5, 0.5])
    return Camera(*intrinsics, np.asarray(mount[:3]) + [0., 0., height], attitude)
