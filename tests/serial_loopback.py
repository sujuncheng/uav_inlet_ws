#!/usr/bin/env python3
"""Check actual ROS->rosserial->PTY payload and correlated PTY->ROS acknowledgements."""
from io import BytesIO
import os
from pathlib import Path
import pty
import select
import signal
import socket
import struct
import subprocess
import sys
import time
import tty

import rosgraph
import rospy
import yaml
from inlet_mission.settings import servo_profile
from rosserial_msgs.msg import TopicInfo
from std_msgs.msg import Int32, Int32MultiArray

from test_mission import CFG, Rig
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/inlet_mission/scripts"))
from inlet_task import Adapter  # noqa: E402


def send(fd, topic, msg):
    data = BytesIO()
    msg.serialize(data)
    body = struct.pack("<H", topic) + data.getvalue()
    length = struct.pack("<H", len(body)-2)
    os.write(fd, b"\xff\xfe" + length + bytes([255 - sum(length) % 256]) +
             body + bytes([255 - sum(body) % 256]))


def receive(fd, timeout):
    end = time.monotonic() + timeout

    def read(n):
        data = b""
        while len(data) < n:
            if not select.select([fd], [], [], max(0., end-time.monotonic()))[0]:
                raise TimeoutError("rosserial frame")
            data += os.read(fd, n-len(data))
        return data

    if read(2) != b"\xff\xfe":
        raise ValueError("invalid protocol header")
    length = read(3)
    body = read(int.from_bytes(length[:2], "little")+3)
    if sum(length) % 256 != 255 or sum(body) % 256 != 255:
        raise ValueError("damaged serial frame")
    return int.from_bytes(body[:2], "little"), body[2:-1]


def wait_for(condition, seconds):
    end = time.monotonic() + seconds
    while not condition():
        if time.monotonic() >= end:
            raise TimeoutError("rosserial negotiation or ACK")
        time.sleep(0.01)


def negotiate(fd, before_topic=None):
    if receive(fd, 10)[0] != TopicInfo.ID_PUBLISHER:
        raise ValueError("expected rosserial negotiation")
    for topic, number, name, kind in [(TopicInfo.ID_PUBLISHER, 100, "ack", Int32),
                                      (TopicInfo.ID_SUBSCRIBER, 101, "command", Int32MultiArray)]:
        if before_topic:
            before_topic(name)
        info = TopicInfo(topic_id=number, topic_name="/uav_servo/"+name, message_type=kind._type,
                         md5sum=kind._md5sum, buffer_size=160)
        send(fd, topic, info)


def exercise(fd, vehicle, bridge, channels):
    negotiate(fd)
    wait_for(lambda: bridge.servo.get_num_connections() == 1 and bridge.acks.get_num_connections() == 1, 5)
    angles = [90]*(channels-1) + [120]
    profile = servo_profile(vehicle=vehicle)
    params = rospy.get_param("/uav_servo_serial")
    assert all(params.get(k) == v for k, v in profile.items())
    pubs, subs, _ = map(dict, rosgraph.Master("/serial_probe").getSystemState())
    assert pubs["/uav_servo/ack"] == subs["/uav_servo/command"] == ["/uav_servo_serial"]
    rig = Rig(CFG.with_servo(profile))
    rig.m.release_id += channels
    cmd = rig.to_release()
    with bridge.lock:
        bridge.core = rig.m
        shift = time.monotonic() - rig.m.release_at
        rig.m.delay_at += shift
        rig.m.release_at += shift
        bridge.dispatch(cmd)
    topic, data = receive(fd, 1)
    msg = Int32MultiArray().deserialize(data)
    if (topic != 101 or list(msg.data) != [rig.m.release_id] + angles
            or msg.layout.dim or msg.layout.data_offset):
        raise ValueError("servo wire format")
    send(fd, 100, Int32(data=123))
    time.sleep(0.05)
    if rig.m.phase != "ACK":
        raise ValueError("unrelated ACK accepted")
    send(fd, 100, Int32(data=rig.m.release_id))
    wait_for(lambda: rig.m.phase == "COMPLETE", 1)
    print("[serial] PASS", channels, "channels, ID", rig.m.release_id)


def main():
    if (os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11431"
            or [name for _, name in socket.if_nameindex()] != ["lo"]):
        raise RuntimeError("Use bash tests/run_serial.sh")
    rospy.init_node("inlet_serial_test")
    bridge = Adapter(Rig().m.route, CFG, "/uav_servo")
    for channels in (3, 6):
        check_vehicle(bridge, channels)


def check_vehicle(bridge, channels):
    fd, slave = pty.openpty()
    tty.setraw(slave)
    log = Path(os.environ["ROS_HOME"]) / f"bridge_{channels}.log"
    vehicle = log.parent / f"vehicle {channels}"
    (vehicle / "servo").mkdir(parents=True)
    profile = dict(servo_profile(sim=True), port=os.ttyname(slave), open_deg=120,
                   idle_deg=[90]*channels, channel=channels-1)
    (vehicle / "servo/servo.yaml").write_text(yaml.safe_dump(profile))
    with log.open("w") as stream:
        proc = subprocess.Popen(["roslaunch", "uav_servo", "servo.launch", "vehicle:="+str(vehicle)],
                                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            exercise(fd, vehicle, bridge, channels)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=8)
            os.close(slave)
            os.close(fd)
            print("Bridge log", log)


if __name__ == "__main__":
    main()
