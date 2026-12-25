#!/usr/bin/env python3
"""Postcondition for an intentionally failed SITL run (mission must return 1)."""
import csv
import json
from pathlib import Path
import sys

import yaml


def verify(folder, scenario="two"):
    log = (folder / "mission.log").read_text(encoding="utf8")
    camera = json.loads((folder / "camera.json").read_text())
    with (folder / "tracking.csv").open(encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    if scenario == "lost":
        with (folder / "velocity.csv").open(encoding="utf8") as f:
            motion = list(csv.DictReader(f))
        t = next(float(row["stamp"]) for row in motion if float(row["vz"]) < 0)
        after = [row for row in motion if float(row["stamp"]) > t + 0.35]
        checks = {
            "tiles removed": (folder / "loss_raw.png").is_file() and
                             "Gazebo removed inlet_labels" in (folder / "platform.log").read_text(),
            "descent started": "DESCEND" in log,
            "stop on loss": len(after) >= 10 and
                            all(float(row[key]) == 0 for row in after for key in ("vx", "vy", "vz", "yaw_rate")),
            "no landing": "phase=LANDING" not in log and "visual target lost" in log,
            "no release": not (folder / "result.json").is_file()}
    elif scenario == "no_ack":
        result = json.loads((folder / "result.json").read_text(encoding="utf8"))
        checks = {"locked": result["ground"] == 1 and not result["armed"],
                  "once": result["commands"] == 1 and log.count("send servo") == 1,
                  "no false success": "servo ACK timeout" in log and "phase=COMPLETE" not in log}
    elif scenario == "two":
        route = Path(__file__).resolve().parents[1] / "src/inlet_bringup/config/waypoints.yaml"
        count = len(yaml.safe_load(route.read_text())["waypoints"])
        checks = {
            "all goals": f"waypoint {count}/{count}" in log and "phase=VISUAL" in log,
            "insufficient labels": any(row["phase"] == "VISUAL" and row["reason"] == "only 2 code(s)"
                                      for row in rows),
            "expected termination": "visual target lost" in log and "phase=FAILED" in log,
            "never tracked or landed": all(state not in log for state in
                                           ("phase=PAUSING", "phase=TRACK", "phase=LANDING", "phase=ACK")),
            "no servo": not (folder / "result.json").is_file() and "send servo" not in log}
    else:
        raise ValueError("expected two, lost or no_ack")
    checks["terminated"] = "phase=FAILED" in log
    checks["Gazebo camera"] = camera["source"] == camera["info_source"] == "/gazebo"
    if not all(checks.values()):
        raise RuntimeError(checks)
    print("[negative SITL] PASS", ", ".join(checks))


if __name__ == "__main__":
    verify(Path(sys.argv[1]), *sys.argv[2:])
