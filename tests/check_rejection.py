#!/usr/bin/env python3
"""Postcondition for an intentionally failed SITL run (mission must return 1)."""
import csv
import json
import math
from pathlib import Path
import re
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/inlet_vision/src"))
from inlet_vision.config_paths import config_path  # noqa: E402


def verify(folder, scenario="two"):
    log = (folder / "mission.log").read_text(encoding="utf8")
    camera = json.loads((folder / "camera.json").read_text())
    with (folder / "tracking.csv").open(encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    if scenario == "lost":
        with (folder / "velocity.csv").open(encoding="utf8") as f:
            motion = list(csv.DictReader(f))
        t = next(float(row["stamp"]) for row in motion if float(row["vz"]) < 0)
        mission = config_path("mission.yaml", sim=True, snapshot=folder)
        max_age = yaml.safe_load(mission.read_text())["approach"]["observation_max_age_s"]
        # Model deletion is asynchronous. Measure expiry from the actual last
        # valid camera timestamp, not the earlier request to delete the model.
        last = max(float(row["stamp"]) for row in rows if row["phase"] == "TRACK" and row["valid"] == "1")
        after = [row for row in motion if float(row["stamp"]) > last + max_age]
        checks = {
            "tiles removed": (folder / "loss_raw.png").is_file() and
                             "Gazebo removed inlet_labels" in (folder / "platform.log").read_text(),
            "descent started": "DESCEND" in log,
            "camera loss": abs(last-t) <= max_age and "visual review expired" in log,
            "stop on loss": len(after) >= 10 and
                            all(float(row[key]) == 0 for row in after for key in ("vx", "vy", "vz", "yaw_rate")),
            "no landing": "phase=LANDING" not in log and "visual target lost" in log,
            "no release": not (folder / "result.json").is_file()}
    elif scenario == "no_ack":
        result = json.loads((folder / "result.json").read_text(encoding="utf8"))
        checks = {"locked": result["ground"] == 1 and not result["armed"],
                  "once": result["commands"] == 1 and log.count("send servo") == 1,
                  "no false success": "servo ACK timeout" in log and "phase=COMPLETE" not in log}
    elif scenario in ("two", "three"):
        route = config_path("waypoints.yaml", sim=True, snapshot=folder)
        count = len(yaml.safe_load(route.read_text())["waypoints"])
        n = 3 if scenario == "three" else 2
        seen = any(r["phase"] in ("VISUAL", "COARSE") and bin(int(r["mask"])).count("1") == n
                   for r in rows)
        with (folder / "velocity.csv").open(encoding="utf8") as f:
            motion = list(csv.DictReader(f))
        profile = yaml.safe_load((folder / "mission.yaml").read_text())["approach"]
        cap = min(profile["max_xy_mps"], profile.get("coarse_max_xy_mps", .06))
        speeds = [math.hypot(float(v["vx"]), float(v["vy"])) for v in motion]
        checks = {
            "all goals": f"waypoint {count}/{count}" in log and "phase=VISUAL" in log,
            "insufficient labels": seen and not any(r["mask"] == "15" for r in rows),
            "centering only": "phase=COARSE" in log and any(speeds) and max(speeds) <= cap+1e-6
                              and all(float(v["vz"]) == float(v["yaw_rate"]) == 0 for v in motion),
            "expected termination": "coarse alignment timeout" in log and "phase=FAILED" in log,
            "never tracked or landed": all(state not in log for state in
                                           ("LOCK map=", "phase=TRACK", "phase=LANDING", "phase=ACK")),
            "no servo": not (folder / "result.json").is_file() and "send servo" not in log}
    elif scenario == "gps":
        # A fixed target cannot follow a drifting GPS frame. Only allow this
        # specific protection outcome if the independent trace proves the drift.
        profile = yaml.safe_load((folder / "mission.yaml").read_text())["approach"]
        lock, = re.findall(r"LOCK map=\(([^)]+)\)", log)
        center = tuple(map(float, lock.split(",")))
        tracked = [r for r in rows if r["phase"] == "TRACK" and r["valid"] == "1"]
        with (folder / "velocity.csv").open(encoding="utf8") as f:
            motion = list(csv.DictReader(f))
        shifts = [math.dist(center, [float(r[k]) for k in ("cx", "cy", "cz")]) for r in tracked]
        checks = {
            "drift from fixed lock": len(shifts) >= 10 and min(shifts[-10:]) > profile["max_target_shift_m"],
            "explicit disagreement": "observation disagrees with locked target" in log
                                     and "visual target inconsistent with lock" in log,
            "velocity stopped": len(motion) >= 10 and all(float(r[k]) == 0 for r in motion[-10:]
                                                           for k in ("vx", "vy", "vz", "yaw_rate")),
            "landing inhibited": "phase=LANDING" not in log and "send servo" not in log
                                 and not (folder / "result.json").is_file()}
    else:
        raise ValueError("unknown rejection scenario " + scenario)
    checks["terminated"] = "phase=FAILED" in log
    checks["Gazebo camera"] = camera["source"] == camera["info_source"] == "/gazebo"
    if not all(checks.values()):
        raise RuntimeError(checks)
    print("[negative SITL] PASS", ", ".join(checks))


if __name__ == "__main__":
    verify(Path(sys.argv[1]), *sys.argv[2:])
