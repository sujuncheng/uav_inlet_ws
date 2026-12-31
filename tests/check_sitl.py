#!/usr/bin/env python3
"""Independent SITL checks from the simulated platform's observed command and ground truth."""
import csv
import json
import math
from pathlib import Path
import re
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/inlet_vision/src"))
from inlet_vision.config_paths import base_workspace, config_path  # noqa: E402


def verify_camera(folder, data, config):
    profile = config["camera"]
    cam = data.get("camera", {})
    frames = (yaml.safe_load((folder / "mission.yaml").read_text())["approach"]["stable_frames"]
              if folder is not None else 5)
    checks = {
        "PX4 downward camera": data.get("airframe") == "iris_downward_depth_camera",
        "Gazebo RGB": cam.get("source") == cam.get("info_source") == "/gazebo"
                      and cam.get("image") == "/iris/camera/rgb/image_raw"
                      and cam.get("info") == "/iris/camera/rgb/camera_info",
        "calibration": cam.get("frame") == "camera_optical_frame"
                       and cam.get("width") == profile["width"] and cam.get("height") == profile["height"]
                       and all(abs(cam["K"][k] - profile["focal_px"]) < 0.1 for k in (0, 4)),
        "matched frames": data.get("valid_visual_frames", 0) >= frames and
                          data.get("synchronized_frames", 0) >= data.get("valid_visual_frames", 0),
    }
    if folder is not None:
        import cv2
        from inlet_vision.board import Board
        from inlet_vision.decode import detect
        board = Board.load(config_path("board.yaml", sim=True, snapshot=folder))
        expected = {board.payload(k) for k in data["markers"]}
        sample = json.loads((folder / "acquired.json").read_text())
        raw = cv2.imread(str(folder / "acquired_raw.png"))
        debug = cv2.imread(str(folder / "acquired_debug.png"))
        shape = (cam["height"], cam["width"], 3)
        checks["acquired image"] = (raw.shape == debug.shape == shape and sample["valid"]
                                    and sample["stamp_ns"] > 0 and sample["mask"] == 15)
        checks["visible textures"] = {k for k, _ in detect(raw, board, retry_empty=True)} == expected
        low = json.loads((folder / "low.json").read_text())
        checks["raw camera after lock"] = (low["source"] == "/gazebo" and low["phase"] == "TRACK"
                                            and low["stamp_ns"] > sample["stamp_ns"]
                                            and cv2.imread(str(folder / "low_raw.png")).shape == shape)
        if data.get("fault") in ("lost", "blink"):
            loss = cv2.imread(str(folder / "loss_raw.png"))
            checks["missing tiles"] = (loss is not None and loss.shape == shape
                                        and not detect(loss, board, retry_empty=True))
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
    autoland = mission.get("autoland", True)
    terminal = "LANDED" if autoland else "DISARMED"
    log = (folder / "mission.log").read_text(encoding="utf8") if current_run else ""
    checks = {
        "route": data["goals"][:count] == [w[:3] for w in waypoints],
        "visual gate": data["waypoint_count_at_visual"] == count,
        "correction": count == data.get("first_reference_after", data["first_velocity_after"]) == data["reached"]
                      == len(data["goals"]) and data.get("reference_count", data["velocity_commands"]) > 0
                      and data["descent_commands"] > 0,
        "ground": data["controller"] == terminal and data["ground"] == 1 and data["armed"] is False,
        "platform": data["deck_xyz"] == [x, y, top] and data["board_xyz"] == [x, y, top + lift]
                    and 0.02 < data["base_xyz"][2] - top < 0.10,
        "fixture xy": data["error_xy_m"] < 0.08,
        "fixture yaw": abs(data["yaw_error_deg"]) < 8.0}
    if current_run:
        checks["one map lock"] = (log.count("LOCK map=") == 1 and
                                  log.index("phase=VISUAL") < log.index("LOCK map=") < log.index("phase=TRACK"))
        with (folder / "velocity.csv").open() as f:
            motion = list(csv.DictReader(f))
        with (folder / "position.csv").open() as f:
            refs = list(csv.DictReader(f))
        # A pause can publish the current-yaw hold before its state callback.
        # Bound POSE_REF with the mission clock and inspect the handover separately.
        handover = re.search(r", ([0-9.]+)\]: \[inlet\] phase=" + ("LANDING" if autoland else "PAUSING"),
                             log[log.index("phase=TRACK"):])
        end_ref = float(handover.group(1))
        with (folder / "setpoints.csv").open() as f:
            raw_targets = list(csv.DictReader(f))
        targets = [r for r in raw_targets if r["state"] == "POSE_REF" and float(r["stamp"]) < end_ref]
        first = next(i for i, r in enumerate(refs) if not r["yaw"])
        descent_refs = refs[first:]
        descent_targets = [r for r in targets if int(r["mask"]) & 1024]
        coarse = [v for v in motion if float(v["stamp"]) < float(refs[0]["stamp"])]
        terminal_v = motion[len(coarse):]
        checks["horizontal framing only"] = all(float(v["vz"]) == float(v["yaw_rate"]) == 0 for v in coarse)
        checks["landing selection"] = data["autoland"] is autoland and data["saw_auto_land"] is autoland
        if autoland:
            checks["PX4 LAND only"] = not terminal_v and "phase=TOUCHDOWN" not in log and "disarm ACK" not in log
        else:
            profile = mission["approach"]
            speed = profile.get("touchdown_speed_mps", .30)
            with (folder / "flight.csv").open() as f:
                flight = [r for r in csv.DictReader(f) if r["phase"] in ("TOUCHDOWN", "LANDING", "DELAY")]
            landed = next((i for i, r in enumerate(flight) if r["armed"] == "1" and r["ground"] == "1"), -1)
            stopped = next((i for i, r in enumerate(flight) if r["armed"] == "0"), -1)
            checks["OFFBOARD until grounded"] = (
                0 < landed < stopped and flight[stopped]["ground"] == "1"
                and all(r["mode"] == "OFFBOARD" for r in flight[:stopped])
                and all(r["ground"] == "1" for r in flight[landed:]))
            checks["OFFBOARD final descent"] = (
                "phase=TOUCHDOWN" in log and "phase=LANDING" in log and data["saw_armed_ground"]
                and sum(float(v["vz"]) == -speed for v in terminal_v) >= 3
                and all(float(v["stamp"]) > float(refs[-1]["stamp"]) and float(v["yaw_rate"]) == 0
                        and float(v["vz"]) in (-speed, 0.) and v["vision_connected"] == "0"
                        and math.hypot(float(v["vx"]), float(v["vy"])) <= profile.get("coarse_max_xy_mps", .06)+1e-6
                        for v in terminal_v))
            heights = re.findall(r"ON_GROUND height=([0-9.]+) m", log)
            checks["ground disarm only once"] = (len(heights) == 1
                and 0 <= float(heights[0]) <= mission["disarm_height_m"] + .00005
                and log.count("disarm ACK success=True result=0") == 1)
            final_targets = [r for r in raw_targets if float(r["stamp"]) >= end_ref]
            # The base controller briefly holds measured yaw in PAUSED/HOVER.
            # Velocity setpoints must never carry yaw or yaw-rate corrections.
            first_v = next(i for i, r in enumerate(final_targets) if int(r["mask"]) & 7 == 7)
            checks["handover holds current heading"] = all(
                float(r["yaw_rate"]) == 0 and (int(r["mask"]) & 1024
                    or abs(math.remainder(float(r["yaw"])-float(r["actual_yaw"]), 2*math.pi)) < math.radians(3))
                for r in final_targets[:first_v])
            checks["velocity descent without yaw"] = (
                any(float(t["vz"]) < -.01 for t in final_targets[first_v:])
                and all(int(t["mask"]) & 1024 and float(t["yaw_rate"]) == 0 and -speed-1e-5 <= float(t["vz"]) <= 0
                        for t in final_targets[first_v:]))
        checks["detector exited"] = (all(v["vision_connected"] == "0" for v in descent_refs)
                                     and "stopping inlet_detector" in (folder / "platform.log").read_text())
        checks["PX4 position control"] = (len(targets) > 5 and all(int(t["mask"]) & 7 == 0 for t in targets))
        checks["altitude held for alignment"] = (first > 1 and max(abs(float(v["z"])-float(refs[0]["z"]))
                                                               for v in refs[:first]) < .01)
        checks["fixed XY during descent"] = all(math.hypot(float(r["x"])-float(refs[-1]["x"]),
                                                          float(r["y"])-float(refs[-1]["y"])) < .001
                                                for r in descent_refs)
        checks["no yaw commands from descent"] = (
            all(not v["yaw"] for v in descent_refs) and len(descent_targets) > 4
            and all(float(v["yaw_rate"]) == 0 and (int(v["mask"]) & 1024)
                    for v in targets[targets.index(descent_targets[0]):]))
        checks["descending positions"] = (float(descent_refs[-1]["z"]) < float(descent_refs[0]["z"]) - .02
                                           and float(descent_targets[-1]["z"]) < float(descent_targets[0]["z"]) - .02)
        descent = re.search(r"\[inlet\] DESCEND .*?yaw_error=([-+0-9.]+) deg", log)
        checks["initial heading tolerance"] = (descent is not None and
                                               abs(float(descent.group(1))) <=
                                               mission["approach"]["yaw_tolerance_deg"] + .005)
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
    if data.get("fault") in ("lost", "blink"):
        event = "removed" if data["fault"] == "lost" else "restored"
        checks["Gazebo " + event + " tiles"] = ("Gazebo " + event + " inlet_labels" in
                                                 (folder / "platform.log").read_text())
        checks["map descent without vision"] = ("[inlet] DESCEND " in log and "[inlet] HOLD " not in log
                                                and "phase=LANDING" in log)
    enabled = mission["release_enabled"]
    checks["release mode"] = data.get("release_enabled", True) is enabled
    if enabled:
        source = folder / "servo.yaml" if current_run else base_workspace() / "src/uav_servo/config/simulation.yaml"
        profile = yaml.safe_load(source.read_text())
        angles = list(profile["idle_deg"])
        angles[profile["channel"]] = profile["open_deg"]
        checks["pusher"] = (data["ground_delay_s"] is not None and
                            data["ground_delay_s"] >= mission["release"]["post_disarm_delay_s"] - 0.05)
        checks["servo"] = (data["commands"] == 1 and data["protocol_ok"] and
                           profile["port"] == "simulated" and data["angles_deg"] == angles)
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
