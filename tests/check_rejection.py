#!/usr/bin/env python3
"""Postcondition for an intentionally failed SITL run (mission must return 1)."""
import csv
import json
import math
from pathlib import Path
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/inlet_vision/src"))
from inlet_vision.config_paths import config_path  # noqa: E402


def verify(folder, scenario="two"):
    log = (folder / "mission.log").read_text(encoding="utf8")
    camera = json.loads((folder / "camera.json").read_text())
    with (folder / "tracking.csv").open(encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    if scenario == "no_ack":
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
        with (folder / "position.csv").open(encoding="utf8") as f:
            references = list(csv.DictReader(f))
        profile = yaml.safe_load((folder / "mission.yaml").read_text())["approach"]
        cap = min(profile["max_xy_mps"], profile.get("coarse_max_xy_mps", .06))
        speeds = [math.hypot(float(v["vx"]), float(v["vy"])) for v in motion]
        checks = {
            "all goals": f"waypoint {count}/{count}" in log and "phase=VISUAL" in log,
            "insufficient labels": seen and not any(r["mask"] == "15" for r in rows),
            "centering only": "phase=COARSE" in log and any(speeds) and max(speeds) <= cap+1e-6
                              and all(float(v["vz"]) == float(v["yaw_rate"]) == 0 for v in motion),
            "expected termination": "coarse alignment timeout" in log and "phase=FAILED" in log,
            "no position references": not references,
            "never tracked or landed": all(state not in log for state in
                                           ("LOCK map=", "phase=TRACK", "phase=LANDING", "phase=ACK")),
            "no servo": not (folder / "result.json").is_file() and "send servo" not in log}
    else:
        raise ValueError("unknown rejection scenario " + scenario)
    checks["terminated"] = "phase=FAILED" in log
    checks["Gazebo camera"] = camera["source"] == camera["info_source"] == "/gazebo"
    if not all(checks.values()):
        raise RuntimeError(checks)
    print("[negative SITL] PASS", ", ".join(checks))


if __name__ == "__main__":
    verify(Path(sys.argv[1]), *sys.argv[2:])
