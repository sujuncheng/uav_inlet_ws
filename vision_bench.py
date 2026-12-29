#!/usr/bin/env python3
"""FI675 / FI01 USB 相机台架预览。仅读取图像，不使用 ROS、飞控或舵机。"""
import argparse
from contextlib import ExitStack
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import yaml


root = Path(__file__).resolve().parent
sys.path[:0] = [str(root / p) for p in ("src/inlet_vision/src", "src/inlet_mission/src", "tools")]
from inlet_vision.board import Board, DIRECTIONS
from inlet_vision.config_paths import config_path
from bench_camera import camera_api, camera_profile, level_camera, read_camera
from inlet_vision.decode import detect
from inlet_vision.geometry import estimate, framing_target
from inlet_vision.overlay import draw_missing


def analyze(frame, board, camera):
    markers = detect(frame, board, retry_empty=camera is not None)
    expected = {board.payload(k): k for k in DIRECTIONS}
    matched = [key for key, _ in markers if key in expected]
    ids = "".join(k for k in DIRECTIONS if board.payload(k) in matched)
    out = frame.copy()
    green, orange = (84, 232, 120), (10, 162, 255)
    lengths = []
    for key, poly in markers:
        if len(poly) < 3:
            continue
        pts = np.rint(poly).astype(np.int32)
        side = np.linalg.norm(poly - np.roll(poly, 1, axis=0), axis=1).min()
        ok = (key in expected and matched.count(key) == 1 and len(poly) == 4
              and side >= board.min_side_px)
        if key in expected:
            lengths.append(side)
        color = green if ok else orange
        cv2.polylines(out, [pts], True, color, 2, cv2.LINE_AA)
        pos = (max(0, pts[:, 0].min()), max(22, pts[:, 1].min() - 6))
        label = key if key in expected else "OTHER"
        cv2.putText(out, f"{label} {side:.0f}px", pos, 0, .62, (15, 15, 15), 4, cv2.LINE_AA)
        cv2.putText(out, f"{label} {side:.0f}px", pos, 0, .62, color, 1, cv2.LINE_AA)
    status = f"{board.station}   QR {len(ids)}/4   {ids or '-'}"
    if lengths:
        status += f"   min {min(lengths):.1f}px / {board.min_side_px:g}px"
    if len(matched) > len(ids):
        status += "   DUPLICATE"
    if len(markers) > len(matched):
        status += f"   other {len(markers) - len(matched)}"
    detail = "DECODE ONLY"
    valid = False
    if camera is not None:
        try:
            fix = estimate(board, camera, markers, allow_framing=True)
            x, y, z = fix.center
            detail = (f"LEVEL   F {x*1000:+.0f}   L {y*1000:+.0f}   D {-z*1000:.0f} mm"
                      f"   U {np.degrees(fix.yaw):+.1f} deg   RMS {fix.rms:.2f}px")
            cv2.drawMarker(out, tuple(np.rint(fix.pixel).astype(int)), (42, 50, 248),
                           cv2.MARKER_CROSS, 26, 3, cv2.LINE_AA)
            if fix.mask != 15:
                dx, dy = framing_target(camera, (0., 0., 0.), fix)
                detail = (f"FRAMING   F {dx*1000:+.0f}   L {dy*1000:+.0f} mm"
                          f"   RMS {fix.rms:.2f}px   NEED UDLR TO LOCK")
                draw_missing(out, board, camera, fix, .6)
            valid = len(ids) >= board.min_codes
        except ValueError as exc:
            detail = "NO FIX   " + str(exc)
    scale = min(.86, max(.34, frame.shape[1] / 1550))
    for i, text in enumerate((status, detail)):
        origin = (8, round((i + 1) * 34 * scale))
        cv2.putText(out, text, origin, 0, scale, (12, 12, 12), 4, cv2.LINE_AA)
        cv2.putText(out, text, origin, 0, scale, (255, 255, 255), 1, cv2.LINE_AA)
    return out, status + "   " + detail, len(ids), valid


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    choice = ap.add_mutually_exclusive_group()
    choice.add_argument("--board", type=Path, help="明确指定码板 YAML 文件")
    choice.add_argument("--fi675", action="store_true", help="仅读取 FI675 码板尺寸与编号")
    source = ap.add_mutually_exclusive_group()
    source.add_argument("--device", help="V4L2 设备编号或 /dev/video* 路径")
    source.add_argument("--photo", type=Path, help="用一张原始图复测，不打开相机")
    ap.add_argument("--vehicle", help="底座机体档案目录，默认读取 sensors.yaml 的 vehicle")
    ap.add_argument("--size", type=int, nargs=2, metavar=("W", "H"), help="解码时临时指定采集分辨率")
    ap.add_argument("--level", action="store_true", help="在固定水平支架上，用实测内外参估算相对位置")
    ap.add_argument("--headless", action="store_true", help="仅在终端显示结果")
    ap.add_argument("--save", action="store_true", help="结束时保存最后一帧的原图和标注图到工作空间 tmp")
    ap.add_argument("--frames", type=int, default=0, help="限制有效读取的帧数，默认连续")
    args = ap.parse_args()
    if args.frames < 0 or (args.size and min(args.size) < 1):
        ap.error("帧数或分辨率无效")
    board_path = config_path("board.yaml", sim=args.fi675, explicit=args.board)
    board = Board.load(board_path)
    if args.fi675 and board.station != "FI675":
        ap.error("所选仿真板的站号不是 FI675，请用 --board 指定实物对应的文件")
    profile = None
    if not args.photo or args.level:
        profile = camera_profile(args.vehicle, raw=not args.level)
    camera = None
    if args.level:
        camera = level_camera(*read_camera(profile=profile))
        if args.size and tuple(args.size) != camera.size:
            ap.error("分辨率须与实测标定一致")
    gui = (not args.headless and bool(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"))
           and not any(s.strip().startswith("GUI:") and "NONE" in s
                       for s in cv2.getBuildInformation().splitlines()))
    print("码板", board_path, "站号", board.station, flush=True)
    print("仅做水平台架定位，坐标相对机体原点" if camera else "仅解码，不计算距离和角度")
    cap = None
    resources = ExitStack()
    count = four = enough = valid_count = 0
    last = 0.
    saved_at = 0
    try:
        if args.photo:
            frame = cv2.imread(str(args.photo), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
            if frame is None:
                raise ValueError("无法读取照片")
        else:
            from uav_cam.capture import open_camera
            options = camera_api().capture_options(profile)
            if args.device is not None:
                device = camera_api().parse_device(args.device)
                if camera and device != options["device"]:
                    ap.error("--level 不能替换机体档案中的相机")
                options["device"] = device
            if args.size:
                options["width"], options["height"] = args.size
            device = options["device"]
            if not isinstance(device, int) and not str(Path(device).resolve()).startswith("/dev/video"):
                ap.error("请指定本机 V4L2 相机设备")
            cap = resources.enter_context(open_camera(**options))
            if not cap.isOpened():
                raise ValueError(f"无法打开 {device}，请检查设备号、权限及其他相机进程")
        while True:
            if cap is not None:
                ok, frame = cap.read()
                if not ok or frame is None:
                    raise ValueError("摄像头读帧失败")
            h, w = frame.shape[:2]
            if count == 0:
                print(f"图像 {w}×{h}", "按 Q 或 Esc 退出，按 S 保存原图和标注图" if gui else "无窗口模式", flush=True)
            if camera and camera.size != (w, h):
                raise ValueError("原始画面与实测标定分辨率不一致")
            preview, text, seen, valid = analyze(frame, board, camera)
            pair = frame, preview
            count += 1
            four += seen == 4
            enough += seen >= board.min_codes
            valid_count += valid
            now = time.monotonic()
            if count == 1 or now - last >= 1 or count == args.frames:
                print(text, flush=True)
                last = now
            if gui:
                scale = min(1., 1280 / w, 800 / h)
                if scale < 1:
                    preview = cv2.resize(preview, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                cv2.imshow("Inlet bench", preview)
                key = cv2.waitKey(0 if args.photo else 1) & 255
                if key in (ord("s"), ord("S")):
                    save(pair)
                    saved_at = count
                if key in (27, ord("q"), ord("Q")):
                    break
            if args.photo or count == args.frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        resources.close()
        if gui:
            cv2.destroyAllWindows()
        if count:
            summary = f"处理 {count} 帧，四码齐全 {four/count:.1%}，解出至少 {board.min_codes} 个不同目标码 {enough/count:.1%}"
            print(summary + (f"，有效定位 {valid_count/count:.1%}" if camera else ""))
    if args.save and count and saved_at != count:
        save(pair)


def save(pair):
    dest = root / "tmp"
    dest.mkdir(exist_ok=True)
    stamp = time.time_ns()
    for label, image in zip(("raw", "preview"), pair):
        path = dest / f"bench_{stamp}_{label}.png"
        ok, data = cv2.imencode(".png", image)
        if not ok:
            raise ValueError("PNG 编码失败")
        with path.open("xb") as f:
            f.write(data.tobytes())
        print("已保存", path, flush=True)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    try:
        main()
    except (OSError, KeyError, TypeError, ValueError, cv2.error, yaml.YAMLError) as err:
        sys.exit(str(err))
