#!/usr/bin/env python3
"""用一张原始下视照片核对四码、投放口和机头朝向。机身须水平。全程离线。"""
import argparse
import math
from pathlib import Path
import sys

import cv2
import numpy as np

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path[:0] = [str(SRC / pkg / "src") for pkg in ("inlet_vision", "inlet_mission")]
from bench_camera import level_camera, load_target, read_camera, sim_camera, sim_target_pose  # noqa: E402
from inlet_vision.board import DIRECTIONS  # noqa: E402
from inlet_vision.decode import detect  # noqa: E402
from inlet_vision.geometry import estimate  # noqa: E402


def report(board, settings, camera, image):
    if image is None or image.shape[1::-1] != camera.size:
        raise ValueError("照片无法读取或原始分辨率与标定不符")
    markers = detect(image, board, retry_empty=True)
    result = estimate(board, camera, markers)
    cfg = settings.approach
    used = "".join(d for i, d in enumerate(DIRECTIONS) if result.mask & (1 << i))
    if settings.station != board.station:
        raise ValueError("站号不满足任务配置")
    dx, dy = result.center[:2] - np.asarray(cfg.outlet_xy_m)
    height = -result.center[2]
    print(f"{board.station}  有效码 {used}  角点重投影 RMS {result.rms:.2f} px")
    if len(used) < 4:
        print("当前帧只够粗调，锁定需要同帧四码。")
    print(f"进料口相对机体原点  前 {result.center[0]*1000:+.1f} mm  "
          f"左 {result.center[1]*1000:+.1f} mm  下 {height*1000:.1f} mm")
    origin = "投放口投影" if settings.release.angles_deg is not None else "机体原点"
    print(f"进料口相对{origin}  前 {dx*1000:+.1f} mm  左 {dy*1000:+.1f} mm  "
          f"水平距离 {math.hypot(dx, dy)*1000:.1f} mm")
    print(f"平台前向相对机头 {math.degrees(result.yaw):+.2f}°  正值向左，负值向右")
    if not cfg.min_height_m <= height <= cfg.max_height_m:
        print("提示：当前高度超出任务视觉接管范围。")
    return markers, result


def preview(board, camera, image, markers, result):
    # Keep the marks outside the modules. The original photo is never overwritten.
    out = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
    allowed = {board.payload(d) for d in DIRECTIONS}
    for key, poly in markers:
        if key in allowed:
            pts = np.rint(poly).astype(np.int32)
            cv2.polylines(out, [pts], True, (10, 160, 230), 2, cv2.LINE_AA)
            xy = (max(0, pts[:, 0].min()), max(18, pts[:, 1].min()-7))
            cv2.putText(out, key, xy, cv2.FONT_HERSHEY_SIMPLEX, 0.52, (100, 44, 12), 2, cv2.LINE_AA)
    center = tuple(np.rint(result.pixel).astype(np.int32))
    length = min(0.1, min(abs(c.real) for c in board.centers.values()) - board.paper_m/2)
    tip = result.center + length * np.array([math.cos(result.yaw), math.sin(result.yaw), 0.])
    end = tuple(np.rint(camera.project(tip[None, :])[0]).astype(np.int32))
    cv2.arrowedLine(out, center, end, (30, 100, 10), 3, cv2.LINE_AA, tipLength=0.25)
    cv2.drawMarker(out, center, (28, 40, 220), cv2.MARKER_CROSS, 25, 3, cv2.LINE_AA)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--sim", action="store_true", help="使用投影码图和已知模拟外参")
    source.add_argument("--photo", type=Path, help="无裁切、无旋转、未去畸变的照片")
    parser.add_argument("--vehicle", help="底座机体档案目录，默认读取 sensors.yaml 的 vehicle")
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--mount", nargs=7, type=float, metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"))
    parser.add_argument("--board", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path, help="另存标注图，支持 PNG 或 JPG")
    args = parser.parse_args()
    if args.sim and (args.calibration or args.mount or args.vehicle):
        parser.error("--sim 使用固定仿真相机，请勿混用实机标定")
    if args.output and (args.output.suffix.lower() not in (".png", ".jpg", ".jpeg")
                        or (args.photo and args.output.resolve() == args.photo.resolve())):
        parser.error("请指定独立的 PNG 或 JPG 输出文件")
    board, settings = load_target(args.sim, args.board, args.config, vehicle=args.vehicle,
                                  calibrated_profile=not args.calibration and not args.mount)
    if args.sim:
        from inlet_vision.synthetic import Station
        camera = level_camera(*sim_camera())
        station = Station(board, SRC / "inlet_bringup/models/inlet_labels/materials/textures")
        center, yaw = sim_target_pose()
        image = station.render(camera, center, math.radians(yaw))
    else:
        camera = level_camera(*read_camera(args.calibration, args.mount, vehicle=args.vehicle))
        image = cv2.imread(str(args.photo), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    markers, result = report(board, settings, camera, image)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(args.output), preview(board, camera, image, markers, result)):
            raise OSError("无法写入标注图")
        print("标注图", args.output)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as exc:
        sys.exit("未通过离线核验  " + str(exc))
