#!/usr/bin/env python3
"""Independent SITL checks from the simulated platform's observed command and ground truth."""
import csv
import json
import math
from pathlib import Path
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/inlet_vision/src"))
from inlet_vision.config_paths import config_path  # noqa: E402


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
        board = Board.load(config_path("board.yaml", sim=True, snapshot=folder))
        expected = {board.payload(k) for k in data["markers"]}
        decoded = []
        for step in ("acquired", "low"):
            sample = json.loads((folder / (step + ".json")).read_text())
            raw = cv2.imread(str(folder / (step + "_raw.png")))
            debug = cv2.imread(str(folder / (step + "_debug.png")))
            names = {k for k, _ in detect(raw, board, retry_empty=True)}
            checks[step + " image"] = (raw.shape == debug.shape == (cam["height"], cam["width"], 3)
                                      and sample["valid"] and sample["stamp_ns"] > 0
                                      and board.min_codes <= len(names) and names <= expected)
            decoded.append(names)
        checks["visible textures"] = set.union(*decoded) == expected
    return checks


def verify(path):
    data = json.loads(Path(path).read_text(encoding="utf8"))
    folder = Path(path).parent
    mission = yaml.safe_load(config_path("mission.yaml", sim=True, snapshot=folder).read_text())
    waypoints = yaml.safe_load(config_path("waypoints.yaml", sim=True, snapshot=folder).read_text())["waypoints"]
    count = len(waypoints)
    simulation = yaml.safe_load(config_path("simulation.yaml", sim=True, snapshot=folder).read_text())
    x, y, top = simulation["station"]["center_m"]
    lift = simulation["station"]["label_lift_m"]
    current_run = Path(path).name == "result.json"
    log = (folder / "mission.log").read_text(encoding="utf8") if current_run else ""
    checks = {
        "route": data["goals"][:count] == [w[:3] for w in waypoints],
        "visual gate": data["waypoint_count_at_visual"] == count,
        "correction": count == data["first_velocity_after"] == data["reached"] == len(data["goals"])
                      and data["velocity_commands"] > 0 and data["descent_commands"] > 0,
        "ground": data["controller"] == "LANDED" and data["ground"] == 1 and data["armed"] is False,
        "platform": data["deck_xyz"] == [x, y, top] and data["board_xyz"] == [x, y, top + lift]
                    and 0.02 < data["base_xyz"][2] - top < 0.10,
        "fixture xy": data["error_xy_m"] < 0.08,
        "fixture yaw": abs(data["yaw_error_deg"]) < 8.0}
    if current_run:
        checks["one map lock"] = (log.count("LOCK map=") == 1 and
                                  log.index("phase=VISUAL") < log.index("LOCK map=") < log.index("phase=TRACK"))
        checks["four-code acquisition"] = json.loads((folder / "acquired.json").read_text())["mask"] == 15
    if data.get("fault") == "edge":
        with (folder / "velocity.csv").open() as f:
            coarse = [r for r in csv.DictReader(f) if r["phase"] == "COARSE"]
        with (folder / "tracking.csv").open() as f:
            masks = [int(r["mask"]) for r in csv.DictReader(f) if r["phase"] in ("VISUAL", "COARSE")]
        profile = mission["approach"]
        cap = min(profile["max_xy_mps"], profile.get("coarse_max_xy_mps", .06))
        checks["partial to four"] = (any(bin(m).count("1") in (2, 3) for m in masks[:masks.index(15)])
                                     and log.index("phase=COARSE") < log.index("LOCK map="))
        checks["bounded XY only"] = (any(float(r["vx"]) < -.001 for r in coarse)
                                     and all(math.hypot(float(r["vx"]), float(r["vy"])) <= cap+1e-6
                                             and float(r["vz"]) == float(r["yaw_rate"]) == 0 for r in coarse))
    if data.get("fault") == "blink":
        with (folder / "velocity.csv").open() as f:
            motion = list(csv.DictReader(f))
        with (folder / "tracking.csv").open() as f:
            frames = [r for r in csv.DictReader(f) if r["phase"] == "TRACK"]
        start = next(float(v["stamp"]) for v in motion if float(v["vz"]) < 0)
        lost = next(float(r["stamp"]) for r in frames if float(r["stamp"]) > start
                    and r["valid"] == "0" and r["reason"] == "only 0 code(s)")
        restored = next(float(r["stamp"]) for r in frames if float(r["stamp"]) > lost and r["valid"] == "1")
        during = [v for v in motion if lost <= float(v["stamp"]) <= restored]
        checks["brief real occlusion"] = ((folder / "loss_raw.png").is_file()
                                          and 0 < restored - lost <= mission["approach"]["observation_max_age_s"])
        checks["continuous descent"] = (bool(during) and all(float(v["vz"]) < 0 for v in during)
                                         and log.count("[inlet] DESCEND ") == 1 and "[inlet] HOLD " not in log)
    enabled = mission.get("release_enabled", True)
    checks["release mode"] = data.get("release_enabled", True) is enabled
    if enabled:
        checks["pusher"] = (data["ground_delay_s"] is not None and
                            data["ground_delay_s"] >= mission["release"]["post_disarm_delay_s"] - 0.05)
        checks["servo"] = (data["commands"] == 1 and data["protocol_ok"] and
                           data["angles_deg"] == mission["release"]["angles_deg"])
    else:
        checks["no release"] = (data["commands"] == 0 and data["angles_deg"] == []
                                and data["ground_delay_s"] is None and data["protocol_ok"] is None
                                and "phase=COMPLETE" in log and "phase=LANDING" in log
                                and not any(s in log for s in ("phase=DELAY", "phase=ACK", "send servo")))
    capture_folder = folder if current_run else None
    checks.update(verify_camera(capture_folder, data, simulation))
    print(json.dumps(data, indent=2))
    if not all(checks.values()):
        raise ValueError("SITL verification failed: " + str(checks))
    print("[SITL] PASS", ", ".join(checks))


if __name__ == "__main__":
    verify(sys.argv[1])
