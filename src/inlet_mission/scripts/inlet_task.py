#!/usr/bin/env python3
"""One ROS caller owns all flight goals, renewals and the land service."""
import argparse
import math
import os
import secrets
import sys
import threading
import time
from urllib.parse import urlsplit

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State, ExtendedState
import rosgraph
import rospy
from std_msgs.msg import Bool, String, Time, Int32MultiArray, Int32
from std_srvs.srv import Trigger

from inlet_vision.msg import InletObservation
from inlet_mission.guidance import Fix
from inlet_mission.mission import Mission
from inlet_mission.settings import Route, Settings


def check_graph(sim, cfg):
    uri = urlsplit(os.environ.get("ROS_MASTER_URI", "http://localhost:11311"))
    if sim != (uri.port == 11321) or (sim and uri.hostname != "127.0.0.1"):
        raise ValueError("simulation requires dedicated http://127.0.0.1:11321")
    if not sim and not cfg.physical_verified:
        raise ValueError("实机配置尚未核验，检查相机、航线、推杆和舵机后设置 physical_verified")
    graph = rosgraph.Master("/inlet_preflight")
    clock = graph.getParam("/use_sim_time") if graph.hasParam("/use_sim_time") else False
    if clock is not sim or graph.getParam("/uav_ctrl_node/if_physical") is not (not sim):
        raise ValueError("ROS clock or uav_ctrl mode disagrees with selected platform")
    if not graph.getParam("/uav_ctrl_node/goal_heartbeat_timeout") > 0:
        raise ValueError("controller heartbeat watchdog must be enabled")
    base = "/inlet_sim/servo" if sim else "/uav_servo"
    pubs = dict(graph.getSystemState()[0])
    if sim and any(pubs.get("/iris/camera/rgb/"+name) != ["/gazebo"]
                   for name in ("image_raw", "camera_info")):
        raise ValueError("SITL needs the native Gazebo downward RGB camera and calibration")
    for name in ("/uav_ctrl/cmd_pose", "/uav_ctrl/cmd_vel", "/uav_ctrl/goal_heartbeat", base+"/command"):
        if pubs.get(name):
            raise ValueError("另有控制源 %s %s" % (name, pubs[name]))
    if set(pubs.get("/mavros/setpoint_raw/local", [])) != {"/uav_ctrl_node"}:
        raise ValueError("expected a single uav_ctrl_node setpoint publisher")
    if len(pubs.get("/inlet/observation", [])) != 1:
        raise ValueError("expected one inlet vision node")
    return base


def rostime(ns):
    return rospy.Time(*divmod(ns, 1000000000))


def pose_message(goal):
    msg = PoseStamped()
    msg.header.stamp, msg.header.frame_id = rostime(goal.stamp_ns), goal.frame
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, yaw = goal.waypoint
    if yaw is not None:
        half = math.radians(yaw) / 2
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(half), math.cos(half)
    return msg


class Adapter:
    def __init__(self, route, cfg, servo):
        self.lock = threading.RLock()
        self.core = Mission(route, cfg, time.monotonic(), secrets.randbelow(2147483647) + 1)
        self.status = rospy.Publisher("/inlet/phase", String, queue_size=5, latch=True)
        self.poses = rospy.Publisher("/uav_ctrl/cmd_pose", PoseStamped, queue_size=1)
        self.beats = rospy.Publisher("/uav_ctrl/goal_heartbeat", Time, queue_size=1)
        self.velocity = rospy.Publisher("/uav_ctrl/cmd_vel", TwistStamped, queue_size=1)
        self.services = {name: rospy.ServiceProxy("/uav_ctrl/"+name.lower(), Trigger)
                         for name in ("HOVER", "RESUME", "LAND")}
        self.servo = rospy.Publisher(servo+"/command", Int32MultiArray, queue_size=1, latch=False)
        self.acks = rospy.Subscriber(servo+"/ack", Int32, self.ack, queue_size=8)
        self.receipts = [rospy.Subscriber("/uav_ctrl/"+name+"_stamp", Time,
                                          self.receipt, name, queue_size=10)
                         for name in ("accepted", "reached", "rejected", "cancelled")]
        self.subs = [rospy.Subscriber("/uav_ctrl/"+name, kind, self.controller, name, queue_size=10)
                     for name, kind in (("state", String), ("ready", Bool), ("arrived", Bool))]
        for topic, kind, handler in (
                ("/mavros/state", State, self.fcu),
                ("/mavros/extended_state", ExtendedState, self.ground),
                ("/mavros/local_position/pose", PoseStamped, self.pose),
                ("/mavros/local_position/velocity_local", TwistStamped, self.speed),
                ("/inlet/observation", InletObservation, self.observation)):
            self.subs.append(rospy.Subscriber(topic, kind, handler, queue_size=10))

    @staticmethod
    def timing(msg):
        return msg.header.stamp.to_sec(), rospy.Time.now().to_sec(), time.monotonic()

    def controller(self, msg, name):
        with self.lock:
            self.core.controller(name, msg.data, time.monotonic())

    def receipt(self, msg, name):
        with self.lock:
            self.core.receipt(name, msg.data.to_nsec(), time.monotonic())

    def ack(self, msg):
        with self.lock:
            self.core.ack(msg.data, time.monotonic())

    def fcu(self, msg):
        with self.lock:
            self.core.fcu(msg.connected, msg.armed, msg.mode, *self.timing(msg))

    def ground(self, msg):
        with self.lock:
            self.core.ground(msg.landed_state, *self.timing(msg))

    def pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        n = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if msg.header.frame_id != "map" or not 0.90 < n < 1.10:
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), n-2*(q.y*q.y+q.z*q.z))
        tilt = math.acos(max(-1., min(1., 1-2*(q.x*q.x+q.y*q.y)/n)))
        with self.lock:
            self.core.position((p.x, p.y, p.z, yaw, tilt), *self.timing(msg))

    def speed(self, msg):
        v = msg.twist.linear
        with self.lock:
            self.core.velocity(math.hypot(v.x, v.y, v.z), *self.timing(msg))

    def observation(self, msg):
        c = msg.center
        fix = None
        ready = msg.header.frame_id == "map" and msg.camera_ready
        if ready and msg.valid and math.isfinite(msg.rms_px) and msg.rms_px >= 0:
            fix = Fix(msg.header.stamp.to_sec(), (c.x, c.y, c.z), msg.yaw, msg.marker_mask)
        with self.lock:
            self.core.observation(msg.station, ready, fix, *self.timing(msg))

    def call_service(self, kind, phase):
        with self.lock:
            if self.core.phase != phase or rospy.is_shutdown():
                return
        try:
            ok = self.services[kind]().success
        except (rospy.ServiceException, rospy.ROSException, OSError) as exc:
            rospy.logerr("[inlet] %s service: %s", kind, exc)
            ok = False
        with self.lock:
            if kind == "LAND":
                self.core.land_response(ok, time.monotonic())
            else:
                self.core.switch_response(phase, ok, time.monotonic())

    def dispatch(self, command):
        kind, data = command.kind, command.data
        if kind == "POSE":
            rospy.loginfo("[inlet] %s %s %s", data.label, data.frame, data.waypoint)
            self.poses.publish(pose_message(data))
        elif kind == "HEARTBEAT":
            self.beats.publish(Time(data=rostime(data)))
        elif kind == "VELOCITY":
            ns, (vx, vy, vz, rate) = data
            msg = TwistStamped()
            msg.header.stamp, msg.header.frame_id = rostime(ns), "map"
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = vx, vy, vz
            msg.twist.angular.z = rate
            self.velocity.publish(msg)
        elif kind in self.services:
            if self.core.emergency:
                rospy.logerr("[inlet] waypoint timeout, contingency land, no release")
            threading.Thread(target=self.call_service, args=(kind, self.core.phase), daemon=True).start()
        elif kind == "RELEASE":
            rospy.loginfo("[inlet] send servo id=%d once, elapsed=%.3f s", data[0],
                          time.monotonic() - self.core.delay_at)
            self.servo.publish(Int32MultiArray(data=data))

    def run(self):
        phase = decision = None
        for name in self.services:
            rospy.wait_for_service("/uav_ctrl/"+name.lower(), timeout=min(2., self.core.route.startup))
        while not rospy.is_shutdown():
            with self.lock:
                links = all(t.get_num_connections() for t in [self.poses, self.beats, self.velocity, *self.receipts])
                servo = self.servo.get_num_connections() > 0 and self.acks.get_num_connections() == 1
                command = self.core.tick(time.monotonic(), rospy.Time.now().to_nsec(), links, servo)
                if self.core.decision and (not decision or decision.action != self.core.decision.action):
                    decision = self.core.decision
                    rospy.loginfo("[inlet] %s error=%.3f m height=%.3f m yaw_error=%.2f deg",
                                  decision.action, decision.error, decision.height,
                                  math.degrees(decision.yaw_error))
                if phase != self.core.phase:
                    phase = self.core.phase
                    rospy.loginfo("[inlet] phase=%s", phase)
                    self.status.publish(String(data=phase))
                if self.core.done:
                    level = rospy.loginfo if phase == "COMPLETE" else rospy.logerr
                    level("[inlet] %s", self.core.reason)
                    return 0 if phase == "COMPLETE" else 1
                if command and not rospy.is_shutdown():
                    self.dispatch(command)
            time.sleep(0.025)
        return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--sim", action="store_true")
    target.add_argument("--physical", action="store_true")
    parser.add_argument("--waypoints", required=True)
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    cfg = Settings.load(args.config)
    route = Route.load(args.waypoints)
    servo = check_graph(args.sim, cfg)
    rospy.init_node("inlet_task", anonymous=True)
    return Adapter(route, cfg, servo).run()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        sys.exit("[inlet] 任务中止，请核实控制器、飞控和机构状态。%s" % exc)
