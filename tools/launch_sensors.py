#!/usr/bin/env python3
"""Launch the base airframe camera, optional inlet vision and servo bridge."""
import argparse
import os
from pathlib import Path
import shlex
import sys

import yaml

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path[:0] = [str(SRC / "inlet_vision/src"), str(SRC / "inlet_mission/src")]
from inlet_vision.config import number, read_yaml
from inlet_vision.config_paths import config_path


def launch_args(args):
    from bench_camera import camera_profile, level_camera, read_camera
    from inlet_vision.board import Board

    path = config_path("sensors.yaml", explicit=args.sensors)
    settings = read_yaml(path)
    # An upgraded installation can retain the old sensors.yaml. Never pass
    # its capture or mounting values to the base camera driver.
    legacy = {"device_id", "fps", "raw_size", "fourcc", "capture_fps", "exposure_ms", "mount_xyz_q"}
    extra = settings.keys() - {"vehicle", "servo", "port", "baud"} - legacy
    if extra:
        raise ValueError("sensors.yaml 多余字段 " + str(sorted(extra)))
    if settings.keys() & legacy:
        print("[inlet] 旧 sensors.yaml 的相机字段已停用。请在 base 的机体档案中维护相机参数。", flush=True)
    cfg = camera_profile(args.vehicle, sensors=settings, raw=args.camera_only)
    number(cfg.get("fps", 30), "fps")
    if args.camera_only:
        command = ["roslaunch", "uav_cam", "camera.launch", "config_file:=" + cfg["config_file"],
                   "raw_only:=true"]
        if args.size:
            if min(args.size) <= 0:
                raise ValueError("--size 需要两个正整数，按宽、高排列")
            command.extend([f"width:={args.size[0]}", f"height:={args.size[1]}"])
        return command

    board = config_path("board.yaml", explicit=args.board)
    station = Board.load(board).station
    print(f"[inlet] sensors={path}  board={board}  station={station}", flush=True)
    intrinsics, mount = read_camera(profile=cfg)
    level_camera(intrinsics, mount)  # Validate the distortion model and downward direction.
    image = cfg.get("image_topic", "/usb_cam/image_raw")
    info = cfg.get("info_topic", "/usb_cam/camera_info")
    optical = cfg.get("frame_id", "camera_optical_frame")
    link = cfg.get("camera_link", "camera_link")
    if not all(isinstance(v, str) and v.strip() for v in (image, info, optical, link)):
        raise ValueError("无效的相机话题或坐标系")
    if image.lstrip("/") == info.lstrip("/") or len({"base_link", link, optical}) != 3:
        raise ValueError("相机话题或坐标系重名")
    vision = [f"board:={board}", f"image:={image}", f"info:={info}", f"optical_frame:={optical}"]
    if args.vision_only:
        return ["roslaunch", "inlet_bringup", "vision.launch", *vision]
    if type(settings.get("servo")) is not bool:
        raise ValueError("servo 必须为布尔值")
    servo = settings["servo"] if args.servo is None else args.servo
    if servo and (not isinstance(settings.get("port"), str) or not settings["port"].strip()
                  or type(settings.get("baud")) is not int or settings["baud"] <= 0):
        raise ValueError("启用舵机前请填写实测 port 和 baud")
    vehicle = Path(cfg["config_file"]).parent.parent
    command = ["roslaunch", "inlet_bringup", "physical_sensors.launch", f"vehicle:={vehicle}",
               *vision, "servo:=" + str(servo).lower()]
    if servo:
        command.extend(["port:=" + settings["port"], "baud:=" + str(settings["baud"])])
    return command


def main():
    parser = argparse.ArgumentParser(description="从底座机体档案启动相机、四码识别和可选舵机。")
    parser.add_argument("--vehicle", help="底座机体目录，绝对路径或相对 UAV_BASE_WS 的路径")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--camera-only", action="store_true", help="只采集原图，不用内外参、定位和舵机")
    mode.add_argument("--vision-only", action="store_true", help="相机已在运行时仅重启四码识别")
    parser.add_argument("--size", nargs=2, type=int, metavar=("WIDTH", "HEIGHT"),
                        help="仅 --camera-only 可覆盖底座的分辨率")
    parser.add_argument("--sensors", type=Path)
    parser.add_argument("--board", type=Path)
    parser.add_argument("--check", action="store_true", help="只检查并显示启动命令，不连接设备")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--servo", dest="servo", action="store_true")
    group.add_argument("--no-servo", dest="servo", action="store_false")
    parser.set_defaults(servo=None)
    args = parser.parse_args()
    if args.vision_only and args.servo is not None:
        parser.error("--vision-only 独立于舵机，不能指定 --servo 或 --no-servo")
    if args.camera_only and (args.servo or args.board):
        parser.error("--camera-only 不能与 --servo 或 --board 同用")
    if args.size and not args.camera_only:
        parser.error("--size 仅用于 --camera-only，定位使用底座的实测标定分辨率")
    try:
        command = launch_args(args)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        tip = "" if args.camera_only else "。如只需原图，可运行 bash start_sensors.sh --camera-only"
        parser.error(str(exc) + tip)
    if args.check:
        print(shlex.join(command))
        return
    os.execvp(command[0], command)


if __name__ == "__main__":
    main()
