"""FI675 bench inspection. No map, flight observations, actuator or control interfaces."""
from collections import deque
import os
import time

import cv2
import numpy as np

from .board import DIRECTIONS
from .decode import detect
from .geometry import estimate, framing_target
from .overlay import draw_missing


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
                      f"   YAW {np.degrees(fix.yaw):+.1f} deg   RMS {fix.rms:.2f}px")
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


def inspect(frames, board, camera, args, dest, publish=None):
    """Use the same display and measurements for a ROS stream or an offline photograph."""
    cv2.setNumThreads(1)
    gui = (not args.headless and bool(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"))
           and not any(s.strip().startswith("GUI:") and "NONE" in s
                       for s in cv2.getBuildInformation().splitlines()))
    print("仅做水平台架定位，坐标相对机体原点" if camera else "仅解码，不计算距离和角度", flush=True)
    count = four = enough = valid_count = 0
    last = 0.
    saved_at = 0
    try:
        for frame, header in frames:
            h, w = frame.shape[:2]
            if count == 0:
                print(f"图像 {w}×{h}", "按 Q 或 Esc 退出，按 S 保存原图和标注图" if gui else "无窗口模式", flush=True)
            if camera and camera.size != (w, h):
                raise ValueError("原始画面与实测标定分辨率不一致")
            preview, text, seen, valid = analyze(frame, board, camera)
            if publish:
                publish(preview, header)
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
                    save(pair, dest)
                    saved_at = count
                if key in (27, ord("q"), ord("Q")):
                    break
            if args.photo or count == args.frames:
                break
    finally:
        if gui:
            cv2.destroyAllWindows()
        if count:
            summary = f"处理 {count} 帧，四码齐全 {four/count:.1%}，解出至少 {board.min_codes} 个不同目标码 {enough/count:.1%}"
            print(summary + (f"，有效定位 {valid_count/count:.1%}" if camera else ""))
        if args.save and count and saved_at != count:
            save(pair, dest)


def save(pair, dest):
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


def photo(path):
    frame = cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if frame is None:
        raise ValueError("无法读取照片 " + str(path))
    return [(frame, None)]


def run_preview(topic, frame_id, board, camera, args, dest, ensure_live):
    """This process is the recognition node. Consume only the newest native camera frame."""
    import rospy
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image

    rospy.init_node("inlet_preview", disable_signals=True, argv=["inlet_preview"])
    bridge = CvBridge()
    pending = deque(maxlen=1)
    debug = rospy.Publisher("/inlet/debug_image", Image, queue_size=1)

    def publish(image, header):
        if debug.get_num_connections():
            msg = bridge.cv2_to_imgmsg(image, encoding="bgr8")
            msg.header = header
            debug.publish(msg)

    def frames():
        deadline = time.monotonic() + 12.
        while not rospy.is_shutdown():
            ensure_live()
            if not pending:
                if time.monotonic() >= deadline:
                    raise RuntimeError("相机图像超时 " + topic)
                time.sleep(.01)
                continue
            msg = pending.popleft()
            if msg._connection_header.get("callerid") != "/uav_cam_node" or msg.header.frame_id != frame_id:
                raise RuntimeError("相机图像来源或坐标系不一致，请检查 " + topic)
            yield bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8"), msg.header
            deadline = time.monotonic() + 5.

    sub = rospy.Subscriber(topic, Image, pending.append, queue_size=1, buff_size=2**24)
    try:
        inspect(frames(), board, camera, args, dest, publish)
    finally:
        sub.unregister()
        rospy.signal_shutdown("preview ended")
