#!/usr/bin/env python3
"""Predict QR readability from measured intrinsics and the same camera mount used by uav_cam."""
import argparse
import math
from pathlib import Path
import sys

import numpy as np

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path[:0] = [str(SRC / pkg / "src") for pkg in ("inlet_vision", "inlet_mission")]
from inlet_vision.board import Board  # noqa: E402
from bench_camera import level_camera, read_camera, sim_camera  # noqa: E402
from inlet_mission.settings import Settings  # noqa: E402


def check(board, settings, intrinsics, mount, height, yaw, offset):
    cam = level_camera(intrinsics, mount, height)
    size = cam.size
    a = settings.approach
    if not board.min_camera_height_m <= cam.xyz[2] <= board.max_camera_height_m:
        raise ValueError("相机高度不在有效定位范围内")
    visible, sides, gaps = [], [], []
    for theta in np.linspace(0., 2*math.pi, 16, endpoint=False):
        center = [a.outlet_xy_m[0] + offset*math.cos(theta),
                  a.outlet_xy_m[1] + offset*math.sin(theta), 0.]
        n = 0
        for key, loc in board.centers.items():
            for scale in (1., board.paper_m / board.symbol_size_m):
                corners = (loc + scale * (np.asarray(board.corners(key))-loc)) * np.exp(1j*yaw)
                xyz = center + np.column_stack((corners.real, corners.imag, np.zeros(4)))
                uv = cam.project(xyz)
                if scale == 1.:
                    side = np.linalg.norm(uv - np.roll(uv, 1, axis=0), axis=1).min()
                    sides.append(side)
                else:
                    gap = min(uv.min(), (size - uv).min())
                    gaps.append(gap)
                    n += int(gap >= 1 and side >= board.min_side_px)
        visible.append(n)
    return min(visible), min(sides), min(gaps)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    group = ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--sim", action="store_true")
    group.add_argument("--calibration", type=Path)
    ap.add_argument("--mount", nargs=7, type=float, metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"))
    ap.add_argument("--height", type=float, default=1.,
                    help="base_link height above board at the last waypoint, not map Z")
    ap.add_argument("--offset", type=float, default=0.15, help="last point horizontal uncertainty (m)")
    ap.add_argument("--yaw", type=float, default=12., help="board U relative to initial heading in degrees")
    ap.add_argument("--board", type=Path, default=SRC / "inlet_vision/config/board.yaml")
    ap.add_argument("--config", type=Path, default=SRC / "inlet_mission/config/mission.yaml")
    args = ap.parse_args()
    board = Board.load(args.board)
    settings = Settings.load(args.config)
    if settings.station != board.station:
        ap.error("任务与码板的 station 不一致")
    a = settings.approach
    if (not a.min_height_m <= args.height <= a.max_height_m or not 0 <= args.offset <= a.capture_radius_m
            or not math.isfinite(args.yaw)):
        ap.error("末点高度、偏移或航向不在视觉接管范围内")
    if args.sim and args.mount:
        ap.error("--sim 使用固定仿真相机，请勿混用实机外参")
    try:
        intrinsics, mount = sim_camera() if args.sim else read_camera(args.calibration, args.mount)
    except (OSError, ValueError, TypeError, KeyError) as exc:
        ap.error(str(exc))
    yaw_final = -a.yaw_offset_deg if a.align_yaw else args.yaw
    checks = [("末点", args.height, args.yaw, args.offset),
              ("交接", a.handoff_height_m, yaw_final, a.xy_tolerance_m)]
    ok = True
    print("水平机体，16 个偏移方向，投影检查不含运动模糊和遮挡。")
    for label, height, yaw, offset in checks:
        count, short_side, margin = check(board, settings, intrinsics, mount, height,
                                          math.radians(yaw), offset)
        print(f"{label}  高度 {height:.3f} m  偏移 {offset:.3f} m  最少可见 {count}/4  "
              f"最短码边 {short_side:.1f} px  最小白边外余量 {margin:.1f} px")
        ok &= count >= max(a.min_codes, board.min_codes)
    if not ok:
        sys.exit("码边过小或超出视场。调整布局、视场或交接高度，复测后再飞。")


if __name__ == "__main__":
    main()
