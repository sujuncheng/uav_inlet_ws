#!/usr/bin/env python3
"""Independent SITL checks from the simulated platform's observed command and ground truth."""
import json
from pathlib import Path
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/inlet_vision/src"))


def verify_camera(folder, data, config):
    profile = config["camera"]
    cam = data.get("camera", {})
    checks = {
        "PX4 downward camera": data.get("airframe") == "iris_downward_depth_camera",
        "Gazebo RGB": cam.get("source") == cam.get("info_source") == "/gazebo"
                      and cam.get("image") == "/iris/camera/rgb/image_raw"
                      and cam.get("info") == "/iris/camera/rgb/camera_info",
        "calibration": cam.get("frame") == "camera_optical_frame"
                       and cam.get("width") == profile["width"] and cam.get("height") == profile["height"]
                       and all(abs(cam["K"][k] - profile["focal_px"]) < 0.1 for k in (0, 4)),
        "matched frames": data.get("valid_visual_frames", 0) >= 5 and
                          data.get("synchronized_frames", 0) >= data.get("valid_visual_frames", 0),
    }
    if folder is not None:
        import cv2
        from inlet_vision.board import Board
        from inlet_vision.decode import detect
        board = Board.load(Path(__file__).resolve().parents[1] / "src/inlet_bringup/config/board.yaml")
        expected = {board.payload(k) for k in data["markers"]}
        decoded = []
        for step in ("acquired", "low"):
            sample = json.loads((folder / (step + ".json")).read_text())
            raw = cv2.imread(str(folder / (step + "_raw.png")))
            debug = cv2.imread(str(folder / (step + "_debug.png")))
            names = {k for k, _ in detect(raw, board)}
            checks[step + " image"] = (raw.shape == debug.shape == (cam["height"], cam["width"], 3)
                                      and sample["valid"] and sample["stamp_ns"] > 0
                                      and board.min_codes <= len(names) and names <= expected)
            decoded.append(names)
        checks["visible textures"] = set.union(*decoded) == expected
    return checks


def verify(path):
    data = json.loads(Path(path).read_text(encoding="utf8"))
    src = Path(__file__).resolve().parents[1] / "src"
    folder = src / "inlet_bringup/config"
    mission = yaml.safe_load((src / "inlet_mission/config/mission.yaml").read_text())
    waypoints = yaml.safe_load((folder / "waypoints.yaml").read_text())["waypoints"]
    count = len(waypoints)
    simulation = yaml.safe_load((folder / "simulation.yaml").read_text())
    x, y, top = simulation["station"]["center_m"]
    lift = simulation["station"]["label_lift_m"]
    checks = {
        "route": data["goals"][:count] == [w[:3] for w in waypoints],
        "visual gate": data["waypoint_count_at_visual"] == count,
        "correction": count == data["first_velocity_after"] == data["reached"] == len(data["goals"])
                      and data["velocity_commands"] > 0 and data["descent_commands"] > 0,
        "ground": data["controller"] == "LANDED" and data["ground"] == 1 and data["armed"] is False,
        "platform": data["deck_xyz"] == [x, y, top] and data["board_xyz"] == [x, y, top + lift]
                    and 0.02 < data["base_xyz"][2] - top < 0.10,
        "pusher": data["ground_delay_s"] is not None and
                  data["ground_delay_s"] >= mission["release"]["post_disarm_delay_s"] - 0.05,
        "servo": data["commands"] == 1 and data["protocol_ok"] and
                 data["angles_deg"] == mission["release"]["angles_deg"],
        "fixture xy": data["error_xy_m"] < 0.08,
        "fixture yaw": abs(data["yaw_error_deg"]) < 8.0}
    capture_folder = Path(path).parent if Path(path).name == "result.json" else None
    checks.update(verify_camera(capture_folder, data, simulation))
    print(json.dumps(data, indent=2))
    if not all(checks.values()):
        raise ValueError("SITL verification failed: " + str(checks))
    print("[SITL] PASS", ", ".join(checks))


if __name__ == "__main__":
    verify(sys.argv[1])
