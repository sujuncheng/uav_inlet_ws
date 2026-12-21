"""ROS-free calibration reader for the level-body inspection tools."""
import math
from pathlib import Path

import numpy as np

from inlet_vision.config import read_yaml
from inlet_vision.geometry import Camera, rotation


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
    cfg = read_yaml(Path(__file__).resolve().parents[1] / "src/inlet_bringup/config/simulation.yaml")["camera"]
    w, h, f = cfg["width"], cfg["height"], cfg["focal_px"]
    k = np.array([[f, 0., (w+1)/2], [0., f, (h+1)/2], [0., 0., 1.]])
    q = math.sqrt(0.5)
    return ((w, h), k, [0.] * 5, "plumb_bob"), [*cfg["position_flu_m"], 0., q, 0., q]


def level_camera(intrinsics, mount, height=0.):
    attitude = rotation(mount[3:]) @ rotation([-0.5, 0.5, -0.5, 0.5])
    return Camera(*intrinsics, np.asarray(mount[:3]) + [0., 0., height], attitude)
