"""Isolated launcher integration. Never start a hardware driver or send a flight command."""
import os
from pathlib import Path
import pty
import signal
import socket
import subprocess
import sys
import time
import tty

import cv2
import numpy as np
import rosgraph
import rospy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
from mavros_msgs.srv import CommandBool
from std_msgs.msg import Bool, String, Time
from std_srvs.srv import Trigger

from inlet_vision.board import Board
from inlet_vision.config_paths import template
from inlet_vision.config import read_yaml
from inlet_vision.synthetic import K, SIZE, DOWN, Station
from inlet_vision.geometry import Camera
from inlet_mission.settings import servo_profile

ROOT = Path(__file__).resolve().parents[1]
HOME = Path(os.environ["ROS_HOME"])
VEHICLE = HOME / "test vehicle"
MOUNT = [.09, 0., -.11, 0., .70710678, 0., .70710678]
OFFBOARD_TEST = os.environ.get("INLET_LAUNCH_TEST") == "--offboard"


def write(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(yaml.safe_dump(data))


def setup():
    write(VEHICLE / "vehicle.yaml", dict(model="mid360", fcu_url="/dev/ttyTEST:921600", calibration_date="mock"))
    write(VEHICLE / "mavros.yaml", dict(target_system_id=5))
    (VEHICLE / "lidar.json").write_text('{"MID360": {}, "lidar_configs": [{}]}')
    write(VEHICLE / "mapping.yaml", dict(common=dict(time_offset_lidar_to_imu=0.),
          mapping=dict(extrinsic_T=[0]*3, extrinsic_R=np.eye(3).flatten().tolist())))
    cam = VEHICLE / "camera"
    write(cam / "camera.yaml", dict(device_id=4095, width=SIZE[0], height=SIZE[1], fps=10,
                                   image_topic="/test/raw", info_topic="/test/info"))
    write(cam / "extrinsics.yaml", dict(mount_xyz_q=MOUNT))
    write(cam / "intrinsics.yaml", dict(
        image_width=SIZE[0], image_height=SIZE[1], distortion_model="plumb_bob",
        camera_matrix=dict(data=K.flatten().tolist()), distortion_coefficients=dict(data=[0.]*5),
        rectification_matrix=dict(data=np.eye(3).flatten().tolist()),
        projection_matrix=dict(data=np.column_stack((K, np.zeros(3))).flatten().tolist())))
    station = Station(Board.load(template("board.yaml")), ROOT / "src/inlet_vision/markers")
    camera = Camera(SIZE, K, [0]*5, "plumb_bob", MOUNT[:3], DOWN)
    assert cv2.imwrite(str(HOME / "test.png"), station.render(camera, np.array([.09, -.04, -1.5]), .19))
    write(HOME / "sensors.yaml", dict(vehicle=str(VEHICLE)))
    write(HOME / "waypoints.yaml", dict(waypoints=[[0., 0., 1.]], startup_timeout=6.))
    write(HOME / "mission.yaml", dict(read_yaml(template("mission.yaml")),
                                      physical_verified=True, release_enabled=False, autoland=not OFFBOARD_TEST))


def mavros():
    """Report disarmed on ground. Any arm or disarm command during WAIT fails the test."""
    rospy.init_node("mavros")
    state = rospy.Publisher("/mavros/state", State, queue_size=1)
    ground = rospy.Publisher("/mavros/extended_state", ExtendedState, queue_size=1)
    def reject(_):
        (HOME / "unexpected_command").touch()
        return False, 2
    rospy.Service("/mavros/cmd/arming", CommandBool, reject)
    fcu, landed = State(connected=True, armed=False, mode="POSCTL"), ExtendedState(landed_state=1)
    while not rospy.is_shutdown():
        fcu.header.stamp = landed.header.stamp = rospy.Time.now()
        state.publish(fcu)
        ground.publish(landed)
        time.sleep(.05)


def controller():
    rospy.init_node("uav_ctrl_node")
    rospy.set_param("~if_physical", True)
    rospy.set_param("~goal_heartbeat_timeout", 1.)
    fcu, ground = State(connected=True, armed=False, mode="POSCTL"), ExtendedState(landed_state=1)
    pose, speed = PoseStamped(), TwistStamped()
    pose.header.frame_id = "map"
    pose.pose.orientation.w = 1.
    data = {"/mavros/state": fcu, "/mavros/extended_state": ground, "/mavros/local_position/pose": pose,
            "/mavros/local_position/velocity_local": speed, "/uav_ctrl/state": String(data="WAIT_OFFBOARD"),
            "/uav_ctrl/ready": Bool(data=False)}
    if OFFBOARD_TEST:
        del data["/mavros/state"], data["/mavros/extended_state"]
    pubs = [(rospy.Publisher(topic, type(msg), queue_size=1), msg) for topic, msg in data.items()]
    handles = [rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=1)]
    handles += [rospy.Publisher("/uav_ctrl/" + name + "_stamp", Time, queue_size=1)
                for name in ("accepted", "reached", "rejected", "cancelled")]

    def unexpected(_):
        (HOME / "unexpected_command").touch()

    handles += [rospy.Subscriber("/uav_ctrl/" + name, kind, unexpected)
                for name, kind in (("cmd_pose", PoseStamped), ("cmd_pose_ref", PoseStamped),
                                   ("cmd_vel", TwistStamped), ("goal_heartbeat", Time))]
    names = ("hover", "resume") if OFFBOARD_TEST else ("hover", "resume", "land")
    handles += [rospy.Service("/uav_ctrl/" + name, Trigger, unexpected) for name in names]
    while not rospy.is_shutdown():
        fcu.header.stamp = ground.header.stamp = pose.header.stamp = speed.header.stamp = rospy.Time.now()
        for pub, msg in pubs:
            pub.publish(msg)
        time.sleep(.025)
    (HOME / "controller_stopped").touch()


def run(command, ok=True):
    result = subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=25)
    assert (result.returncode == 0) is ok, result.stdout
    return result.stdout


def exercise():
    setup()
    common = ["--sensors", str(HOME / "sensors.yaml"), "--board", str(template("board.yaml"))]
    vision = ["bash", "start_vision.sh", *common, "--frames", "4", "--headless"]
    physical = ["bash", "start_physical.sh", *common, "--config", str(HOME / "mission.yaml"),
                "--waypoints", str(HOME / "waypoints.yaml")]
    # Probe the physical configurations without a master, including the strictly optional bridge.
    output = run([*physical, "--check"])
    assert "servo:=false" in output
    assert ("autoland=false" if OFFBOARD_TEST else "autoland=true") in output
    enabled = dict(read_yaml(HOME / "mission.yaml"), release_enabled=True)
    write(HOME / "enabled.yaml", enabled)
    check = [*physical, "--check", "--config", str(HOME / "enabled.yaml")]
    assert "servo.yaml" in run(check, ok=False)
    servo = VEHICLE / "servo/servo.yaml"
    write(servo, dict(servo_profile(sim=True), port="/dev/ttyTEST"))
    assert "共用" in run(check, ok=False)
    write(servo, dict(servo_profile(sim=True), port="/dev/ttySERVO"))
    assert "servo:=true" in run(check)
    servo.unlink()
    for extra in ([], ["--level"]):
        output = run([*vision, *extra])
        assert "四码齐全 100.0%" in output and ("LEVEL   F" if extra else "DECODE ONLY") in output, output
    print("[launchers] PASS raw and calibrated camera preview, profile checks", flush=True)

    serial = os.environ.get("INLET_LAUNCH_TEST") == "--serial"
    if serial:
        from serial_loopback import negotiate
        fd, slave = pty.openpty()
        tty.setraw(slave)
        write(servo, dict(servo_profile(sim=True), port=os.ttyname(slave)))
        write(HOME / "mission.yaml", enabled)
    log = HOME / "physical.log"
    with (HOME / "master.log").open("w") as stream:
        master = subprocess.Popen(["roscore"], stdout=stream, stderr=subprocess.STDOUT)
    try:
        graph = rosgraph.Master("/test_entry")
        for _ in range(60):
            try:
                graph.getPid()
                break
            except ConnectionRefusedError:
                time.sleep(.05)
        with log.open("w") as stream:
            task = subprocess.Popen(physical, stdout=stream, stderr=subprocess.STDOUT)
        try:
            if serial:
                def before_topic(name):
                    time.sleep(.4)
                    pubs, subs, _ = map(dict, graph.getSystemState())
                    assert "/inlet/phase" not in pubs and not subs.get("/uav_servo/command")
                    if name == "command":
                        assert pubs.get("/uav_servo/ack") == ["/uav_servo_serial"]

                negotiate(fd, before_topic)
            until = time.monotonic() + 16.
            while "等待遥控器解锁" not in log.read_text():
                assert task.poll() is None and time.monotonic() < until, log.read_text()
                time.sleep(.1)
            # Wait longer than startup_timeout. The pilot has not unlocked.
            time.sleep(6.5)
            assert task.poll() is None and "phase=ROUTE" not in log.read_text(), log.read_text()
            pubs = dict(graph.getSystemState()[0])
            assert pubs.get("/inlet/observation") == ["/inlet_detector"] and "/inlet/phase" in pubs
            if OFFBOARD_TEST:
                services = dict(graph.getSystemState()[2])
                assert "/uav_ctrl/land" not in services and services["/mavros/cmd/arming"] == ["/mavros"]
                print("[launchers] PASS OFFBOARD ready without LAND service")
            if serial:
                assert pubs.get("/uav_servo/ack") == ["/uav_servo_serial"]
                assert pubs["/uav_servo/command"] == pubs["/inlet/phase"]
            else:
                assert not any(topic.startswith("/uav_servo/") for topic in pubs)
            assert "占用" in run(vision, ok=False)
        finally:
            if task.poll() is None:
                task.send_signal(signal.SIGINT)
                task.wait(timeout=12)
        assert task.returncode == 130 and (HOME / "controller_stopped").exists(), log.read_text()
        assert not (HOME / "unexpected_command").exists()
        assert not any(t in dict(graph.getSystemState()[0]) for t in ("/inlet/phase", "/test/raw", "/uav_ctrl/state"))
        if serial:
            print("[launchers] PASS serial bridge, both endpoints required")
        print("[launchers] PASS manual wait, no control output, exclusive camera, ordered exit")
    finally:
        master.terminate()
        master.wait(timeout=5)
        if serial:
            os.close(slave)
            os.close(fd)


if __name__ == "__main__":
    if (os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11311"
            or [name for _, name in socket.if_nameindex()] != ["lo"]
            or Path(os.environ["UAV_BASE_WS"]) != HOME / "base"
            or not (HOME / "capture.py").is_file()):
        raise RuntimeError("Use bash tests/run_launchers.sh")
    if sys.argv[1:] == ["controller"]:
        mock = subprocess.Popen([sys.executable, __file__, "mavros"]) if OFFBOARD_TEST else None
        try:
            controller()
        finally:
            if mock is not None:
                mock.terminate()
                mock.wait(timeout=5)
    elif sys.argv[1:] == ["mavros"]:
        mavros()
    else:
        exercise()
