"""Validate one airframe and build the inlet start commands before opening any device."""
import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import shlex
import subprocess
import sys

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / pkg / "src") for pkg in ("inlet_vision", "inlet_mission")]
from bench_camera import camera_api, camera_profile, level_camera, read_camera
from inlet_mission.settings import Route, Settings, servo_profile
from inlet_vision.board import Board
from inlet_vision.config import number, read_yaml
from inlet_vision.config_paths import base_workspace, config_path
from inlet_vision.inspection import inspect, photo, run_preview
from inlet_session import Session


@dataclass
class CameraPlan:
    config: dict
    image: str
    info: str
    optical: str
    level: object


@dataclass
class PhysicalPlan:
    base: list
    sensors: list
    task: list
    startup: float
    release: bool
    autoland: bool


def camera_plan(args, calibrated):
    path = config_path("sensors.yaml", explicit=args.sensors)
    sensors = read_yaml(path)
    if set(sensors) != {"vehicle"}:
        raise ValueError(f"{path} 只保留 vehicle，删除旧字段 {sorted(set(sensors) - {'vehicle'})}。"
                         "相机和舵机参数请迁至底座机体的 camera 和 servo 目录")
    cfg = camera_profile(args.vehicle, sensors=sensors, raw=not calibrated)
    number(cfg.get("fps", 30), "fps")
    image = cfg.get("image_topic", "/usb_cam/image_raw")
    info = cfg.get("info_topic", "/usb_cam/camera_info")
    optical = cfg.get("frame_id", "camera_optical_frame")
    link = cfg.get("camera_link", "camera_link")
    if not all(isinstance(v, str) and re.fullmatch(r"/?[A-Za-z][A-Za-z0-9_/]*", v)
               for v in (image, info, optical, link)):
        raise ValueError("无效的相机话题或坐标系")
    image, info = "/" + image.lstrip("/"), "/" + info.lstrip("/")
    if len({image, info, "/inlet/debug_image", "/inlet/observation"}) != 4 or len({"base_link", link, optical}) != 3:
        raise ValueError("相机话题或坐标系重名")
    level = level_camera(*read_camera(profile=cfg)) if calibrated else None
    return CameraPlan(cfg, image, info, optical, level)


def preview_command(args, cam):
    cmd = ["roslaunch", "uav_cam", "camera.launch", "config_file:=" + cam.config["config_file"],
           "raw_only:=" + str(not args.level).lower()]
    device = camera_api().capture_options(cam.config)["device"]
    if args.device is not None:
        override = camera_api().parse_device(args.device)
        if args.level and device != override:
            raise ValueError("--level 不能替换机体档案中的相机")
        device = override
        cmd.append(f"device_id:={device}")
    if type(device) is not int and not re.fullmatch(r"/dev/video\d+", str(Path(device).resolve())):
        raise ValueError("请指定本机 V4L2 相机设备")
    if args.size:
        if args.level and tuple(args.size) != cam.level.size:
            raise ValueError("分辨率须与实测标定一致")
        cmd.extend([f"width:={args.size[0]}", f"height:={args.size[1]}"])
    return cmd


def validate_platform(base, vehicle):
    result = subprocess.run([sys.executable, str(base / "scripts/vehicle.py"), "platform", str(vehicle),
                             "--with-system-id"], text=True, stdout=subprocess.PIPE, check=False)
    if result.returncode or len(result.stdout.splitlines()) != 3:
        raise ValueError("底座机体档案未通过 platform 检查 " + str(vehicle))
    model, fcu, target = result.stdout.splitlines()
    print(f"[inlet] vehicle={vehicle}  lidar={model}  fcu={fcu}  target_system={target}")
    return fcu


def physical_plan(args, cam, board_path, board):
    base = base_workspace()
    vehicle = Path(cam.config["config_file"]).parent.parent.resolve()
    config = config_path("mission.yaml", explicit=args.config)
    waypoints = config_path("waypoints.yaml", explicit=args.waypoints)
    print(f"[inlet] mission={config}  waypoints={waypoints}")
    cfg = Settings.load(config)
    print("[inlet] " + cfg.landing_description)
    if cfg.station != board.station:
        raise ValueError("任务与码板的 station 不一致")
    route = Route.load(waypoints)
    fcu = validate_platform(base, vehicle)
    platform = base / "start_physical.sh"
    if not platform.is_file() or platform.resolve() == ROOT / "start_physical.sh":
        raise ValueError("请核对 UAV_BASE_WS，未找到底座 start_physical.sh")
    if cfg.release_enabled:
        servo = servo_profile(vehicle=vehicle)
        fcu_port = fcu.split("://")[-1].split(":")[0]
        if Path(fcu_port).resolve() == Path(servo["port"]).resolve():
            raise ValueError("舵机与飞控不能共用同一串口")
        cfg = cfg.with_servo(servo)
        print(f"[inlet] 启用舵机 {vehicle / 'servo/servo.yaml'}  {servo['port']}  "
              f"通道 {servo['channel']}  落地上锁后等待 {cfg.release.post_disarm_delay_s:g} s")
    else:
        print("[inlet] release_enabled=false，不启动舵机，按机体原点对准，落地上锁后结束")
    if not cfg.physical_verified:
        raise ValueError("physical_verified=false，完成实机配置核验后再启动")
    platform_cmd = ["bash", str(platform), "--vehicle", str(vehicle)]
    if args.rviz:
        platform_cmd.append("--rviz")
    sensors_cmd = ["roslaunch", "--wait", "inlet_bringup", "physical_sensors.launch",
                   f"vehicle:={vehicle}", f"board:={board_path}", f"image:={cam.image}",
                   f"info:={cam.info}", f"optical_frame:={cam.optical}",
                   "servo:=" + str(cfg.release_enabled).lower()]
    task_cmd = ["rosrun", "inlet_mission", "inlet_task.py", "--physical", "--vehicle", str(vehicle),
                "--waypoints", str(waypoints), "--config", str(config)]
    return PhysicalPlan(platform_cmd, sensors_cmd, task_cmd, route.startup, cfg.release_enabled, cfg.autoland)


def vision(args, board):
    if args.frames < 0 or (args.size and min(args.size) < 1):
        raise ValueError("帧数不能为负，--size 需要两个正整数")
    if args.photo:
        if args.size:
            raise ValueError("--size 仅用于实时相机，照片按原图大小处理")
        camera = camera_plan(args, True).level if args.level else None
        frames = photo(args.photo)
        if args.check:
            if camera and frames[0][0].shape[1::-1] != camera.size:
                raise ValueError("原始画面与实测标定分辨率不一致")
            print("[inlet] 照片检查通过")
            return 0
        inspect(frames, board, camera, args, ROOT / "tmp")
        return 0
    cam = camera_plan(args, args.level)
    command = preview_command(args, cam)
    print(f"[inlet] /inlet_preview  {cam.image} → /inlet/debug_image")
    if args.check:
        print(shlex.join(command))
        return 0
    with Session() as session:
        session.start_preview(cam, command)
        run_preview(cam.image, cam.optical, board, cam.level, args, ROOT / "tmp", session.ensure_live)
    return 0


def parser_for(mode):
    physical = mode == "physical"
    description = ("一键启动底座、相机、识别和任务。等待遥控器解锁和 OFFBOARD，不自动解锁。"
                   if physical else "单独启动底座相机与 FI675 识别预览，不连接飞控、雷达或舵机。")
    parser = argparse.ArgumentParser(prog=f"start_{mode}.sh", description=description, allow_abbrev=False)
    parser.add_argument("--vehicle", help="底座机体目录，绝对路径或相对 UAV_BASE_WS 的路径")
    parser.add_argument("--sensors", type=Path, help="指定机体选择文件")
    parser.add_argument("--board", type=Path, help="指定码板 YAML 文件")
    parser.add_argument("--check", action="store_true", help="仅离线检查配置，不打开设备或启动 ROS")
    if physical:
        parser.add_argument("--config", type=Path, help="指定 mission.yaml")
        parser.add_argument("--waypoints", type=Path, help="指定航线 YAML")
        parser.add_argument("--rviz", action="store_true", help="同时打开底座 RViz")
    else:
        parser.add_argument("--fi675", action="store_true", help="检查码板站号为 FI675")
        source = parser.add_mutually_exclusive_group()
        source.add_argument("--device", help="V4L2 设备编号或 /dev/video* 路径")
        source.add_argument("--photo", type=Path, help="离线复测一张原图，不打开相机")
        parser.add_argument("--size", type=int, nargs=2, metavar=("W", "H"), help="临时指定采集分辨率")
        parser.add_argument("--level", action="store_true", help="用底座实测内外参估算水平台架相对位姿")
        parser.add_argument("--headless", action="store_true", help="关闭预览窗口")
        parser.add_argument("--save", action="store_true", help="保存最后一帧原图和标注图至 tmp")
        parser.add_argument("--frames", type=int, default=0, help="处理指定帧数后退出，默认连续")
    return parser


def main(mode, argv=None):
    parser = parser_for(mode)
    args = parser.parse_args(argv)
    try:
        path = config_path("board.yaml", explicit=args.board)
        board = Board.load(path)
        print("码板", path, "站号", board.station)
        if mode == "vision":
            if args.fi675 and board.station != "FI675":
                raise ValueError("请核对 FI675 站号")
            return vision(args, board)
        cam = camera_plan(args, True)
        plan = physical_plan(args, cam, path, board)
        if args.check:
            for cmd in (plan.base, plan.sensors, plan.task):
                print(shlex.join(cmd))
            return 0
        with Session() as session:
            return session.run_physical(cam, plan)
    except (ImportError, KeyError, TypeError, ValueError, cv2.error, yaml.YAMLError) as exc:
        parser.error(str(exc))
    except (RuntimeError, OSError) as exc:
        parser.exit(1, f"[inlet] {exc}\n")
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in ("vision", "physical"):
        sys.exit("请使用 start_vision.sh 或 start_physical.sh")
    sys.exit(main(sys.argv[1], sys.argv[2:]))
