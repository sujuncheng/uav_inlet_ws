#!/usr/bin/env python3
"""Block mission startup until the Gazebo plugin has provided matching calibrated RGB frames."""
import json
import os
from pathlib import Path
import sys
import time

import rosgraph
from inlet_mission.settings import Settings


def main(folder, launch, before_control=False):
    master = rosgraph.Master("/inlet_camera_check")
    topics = ["/iris/camera/rgb/image_raw", "/iris/camera/rgb/camera_info"]
    required = ("/inlet/observation",)
    if Settings.load(folder / "mission.yaml").release_enabled:
        required += ("/inlet_sim/servo/ack",)
    if not before_control:
        required += ("/mavros/setpoint_raw/local",)
    deadline = time.monotonic() + 45
    snapshot = folder / "camera.json"
    pubs = {}
    while time.monotonic() < deadline:
        os.kill(launch, 0)
        try:
            pubs = dict(master.getSystemState()[0])
        except (OSError, rosgraph.MasterError):
            time.sleep(0.2)
            continue
        if all(pubs.get(t) for t in required + tuple(topics)):
            if any(pubs[t] != ["/gazebo"] for t in topics):
                sys.exit("Unexpected camera publishers " + str([pubs[t] for t in topics]))
            if snapshot.is_file():
                try:
                    data = json.loads(snapshot.read_text())
                except json.JSONDecodeError:
                    continue
                print("[camera] /gazebo", data["image"], data["info"],
                      data["width"], "x", data["height"], "fx=%.2f" % data["K"][0])
                return
        time.sleep(0.2)
    print("Camera publishers", {k: v for k, v in pubs.items() if "camera" in k or "inlet" in k})
    missing = [name for name in required + tuple(topics) if not pubs.get(name)]
    if missing:
        sys.exit("Missing SITL publishers " + ", ".join(missing))
    sys.exit("No synchronized Gazebo RGB/CameraInfo/debug sample within 45 s")


if __name__ == "__main__":
    main(Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3:] == ["--before-control"])
