"""ROS-free calibration reader for the level-body inspection tools."""
from dataclasses import replace
import math
from pathlib import Path
import sys

import numpy as np

from inlet_mission.settings import Settings, servo_profile
from inlet_vision.board import Board
from inlet_vision.config import read_yaml
from inlet_vision.config_paths import base_workspace, config_path
from inlet_vision.geometry import Camera, rotation


def load_target(sim, board_path, mission_path, *, vehicle=None, calibrated_profile=False):
    """Select SITL assets only for --sim. Explicit mission files keep their station ID."""
    board = Board.load(config_path("board.yaml", sim=sim, explicit=board_path))
    settings = Settings.load(config_path("mission.yaml", explicit=mission_path))
    if sim and mission_path is None:
        settings = replace(settings, station=board.station, physical_verified=False)
    if settings.release_enabled and (sim or calibrated_profile):
        if not sim and vehicle is None:
            vehicle = read_yaml(config_path("sensors.yaml"))["vehicle"]
        settings = settings.with_servo(servo_profile(sim=sim, vehicle=vehicle))
    return board, settings


def sim_target_pose():
    """Nominal marker centre and forward direction in the level vehicle frame at the final goal."""
    site = read_yaml(config_path("simulation.yaml"))["station"]
    points = read_yaml(config_path("waypoints.yaml", sim=True))["waypoints"]
    yaw = next((p[3] for p in reversed(points) if len(p) == 4), 0.)
    heading = math.radians(yaw)
    dx, dy, dz = np.subtract(site["center_m"], points[-1][:3])
    offset = complex(dx, dy) * np.exp(-1j * heading)
    return np.array([offset.real, offset.imag, dz + site["label_lift_m"]]), site["yaw_deg"] - yaw


def camera_api():
    # Keep --check and photo inspection usable before sourcing a Catkin overlay.
    source = base_workspace() / "src/uav_cam/src"
    if source.is_dir() and str(source) not in sys.path:
        sys.path.insert(0, str(source))
    try:
        from uav_cam import configuration
        if not hasattr(configuration, "read_intrinsics"):
            raise ImportError
    except ImportError as exc:
        raise ValueError("请更新 uav_base_ws 的 uav_cam，核对 UAV_BASE_WS 或加载其 devel/setup.bash") from exc
    return configuration


def camera_profile(vehicle=None, *, sensors=None, raw=False):
    """Resolve the selected base airframe. Never search other airframes for missing files."""
    if vehicle is None:
        if sensors is None:
            sensors = read_yaml(config_path("sensors.yaml"))
        vehicle = sensors.get("vehicle", "")
    if not isinstance(vehicle, (str, Path)):
        raise ValueError("vehicle 需要底座机体目录路径")
    base = base_workspace()
    if not str(vehicle).strip():
        if not raw:
            raise ValueError("请在 sensors.yaml 填写 vehicle 或用 --vehicle 指定底座机体目录")
        source = base / "src/uav_cam/config/camera.yaml"
    else:
        directory = Path(vehicle).expanduser()
        source = base / directory / "camera/camera.yaml"
    api = camera_api()
    config = api.load_camera_config(source)
    capture = api.capture_options(config)
    print(f"[inlet] camera={source}  {capture['width']}x{capture['height']}", flush=True)
    return config


def read_camera(calibration=None, mount=None, *, vehicle=None, profile=None):
    """Use the base profile, or an explicitly paired offline test fixture."""
    api = camera_api()
    if calibration is not None or mount is not None:
        if calibration is None or mount is None or vehicle is not None or profile is not None:
            raise ValueError("离线 --calibration 与 --mount 必须成对使用，不能与 --vehicle 混用")
        cfg = {"mount_xyz_q": mount}
        info = api.read_intrinsics(calibration)
    else:
        cfg = camera_profile(vehicle) if profile is None else profile
        path = api.camera_file(cfg, "calibration_file", "intrinsics.yaml")
        if path is None:
            raise ValueError("所选底座档案未启用内参或缺少 intrinsics.yaml，请在 base 完成标定")
        info = api.read_intrinsics(path)
        capture = api.capture_options(cfg)
        if (info["width"], info["height"]) != (capture["width"], capture["height"]):
            raise ValueError(f"{path} 标定分辨率与底座 camera.yaml 不一致")
        extrinsics = api.camera_file(cfg, "extrinsics_file", "extrinsics.yaml")
        origin = cfg["config_file"] if cfg.get("mount_xyz_q") is not None else extrinsics
        print(f"[inlet] intrinsics={path}  fx={info['K'][0]:.2f} fy={info['K'][4]:.2f}"
              f"  extrinsics={origin}", flush=True)
        if cfg.get("publish_tf", True) is not True or cfg.get("base_frame", "base_link") != "base_link":
            raise ValueError("inlet 需要 base 相机档案 publish_tf: true 和 base_frame: base_link")
    try:
        pose = api.mount_pose(cfg)
    except (TypeError, KeyError, ValueError) as exc:
        raise ValueError(f"请核对相机安装外参 mount_xyz_q（单位四元数 qx qy qz qw）：{exc}") from exc
    if pose is None:
        raise ValueError("底座档案缺少实测外参，请填写 camera/extrinsics.yaml 的 mount_xyz_q")
    values = ((info["width"], info["height"]), info["K"], info["D"], info["distortion_model"])
    return values, pose


def sim_camera():
    cfg = read_yaml(config_path("simulation.yaml"))["camera"]
    w, h, f = cfg["width"], cfg["height"], cfg["focal_px"]
    k = np.array([[f, 0., (w+1)/2], [0., f, (h+1)/2], [0., 0., 1.]])
    q = math.sqrt(0.5)
    return ((w, h), k, [0.] * 5, "plumb_bob"), [*cfg["position_flu_m"], 0., q, 0., q]


def level_camera(intrinsics, mount, height=0.):
    attitude = rotation(mount[3:]) @ rotation([-0.5, 0.5, -0.5, 0.5])
    return Camera(*intrinsics, np.asarray(mount[:3]) + [0., 0., height], attitude)
