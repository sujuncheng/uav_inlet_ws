#!/usr/bin/env python3
"""One ROS caller owns all flight goals, renewals and the land service."""
import argparse
from dataclasses import replace
import math
import os
from pathlib import Path
import secrets
import sys
import threading
import time
from urllib.parse import urlsplit

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State, ExtendedState
from mavros_msgs.srv import CommandBool
import rosgraph
import rospy
from std_msgs.msg import Bool, String, Time, Int32MultiArray, Int32
from std_srvs.srv import Trigger

from inlet_vision.board import Board
from inlet_vision.config_paths import config_path
from inlet_vision.msg import InletObservation
from inlet_mission.guidance import Fix
from inlet_mission.mission import Mission
from inlet_mission.settings import Route, Settings, servo_profile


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
    publishers, subscribers, services = graph.getSystemState()
    pubs, subs = dict(publishers), dict(subscribers)
    if not cfg.autoland:
        if dict(services).get("/mavros/cmd/arming") != ["/mavros"]:
            raise ValueError("OFFBOARD 触地上锁需要 MAVROS 的 /mavros/cmd/arming")
        for topic in ("/mavros/state", "/mavros/extended_state"):
            if pubs.get(topic) != ["/mavros"]:
                raise ValueError("请核对 MAVROS 状态来源 " + topic)
    if sim and any(pubs.get("/iris/camera/rgb/"+name) != ["/gazebo"]
                   for name in ("image_raw", "camera_info")):
        raise ValueError("SITL needs the native Gazebo downward RGB camera and calibration")
    for name in ("/uav_ctrl/cmd_pose", "/uav_ctrl/cmd_vel", "/uav_ctrl/cmd_pose_ref",
                 "/uav_ctrl/goal_heartbeat", base+"/command"):
        if pubs.get(name):
            raise ValueError("另有控制源 %s %s" % (name, pubs[name]))
    if set(pubs.get("/mavros/setpoint_raw/local", [])) != {"/uav_ctrl_node"}:
        raise ValueError("expected a single uav_ctrl_node setpoint publisher")
    if "/uav_ctrl_node" not in subs.get("/uav_ctrl/cmd_pose_ref", []):
        raise ValueError("base 缺少 /uav_ctrl/cmd_pose_ref，请更新并编译 uav_base_ws 后重新启动控制器")
    if not sim and not pubs.get("/inlet/observation"):
        raise ValueError("missing inlet vision node，请检查本次 start_physical.sh 中的相机与识别节点")
    if len(pubs.get("/inlet/observation", [])) != 1:
        raise ValueError("expected one inlet vision node")
    if not sim and cfg.release_enabled:
        missing = []
        if not subs.get(base + "/command"):
            missing.append(base + "/command 无接收端")
        count = len(pubs.get(base + "/ack", []))
        if count != 1:
            missing.append(f"{base}/ack 应有 1 个发布端，实际 {count} 个")
        if missing:
            raise ValueError("投放已启用，舵机预检失败，未启动任务。"
                             + "、".join(missing) + "。请保持锁桨，核对舵机桥接和串口。")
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
    def __init__(self, route, cfg, servo, *, manual_start=False):
        self.lock = threading.RLock()
        self.disarm_sent = False
        self.core = Mission(route, cfg, time.monotonic(), secrets.randbelow(2147483647) + 1,
                            manual_start=manual_start)
        self.status = rospy.Publisher("/inlet/phase", String, queue_size=5, latch=True)
        self.poses = rospy.Publisher("/uav_ctrl/cmd_pose", PoseStamped, queue_size=1)
        self.references = rospy.Publisher("/uav_ctrl/cmd_pose_ref", PoseStamped, queue_size=1)
        self.beats = rospy.Publisher("/uav_ctrl/goal_heartbeat", Time, queue_size=1)
        self.velocity = rospy.Publisher("/uav_ctrl/cmd_vel", TwistStamped, queue_size=1)
        self.services = {name: rospy.ServiceProxy("/uav_ctrl/"+name.lower(), Trigger)
                         for name in ("HOVER", "RESUME")}
        if cfg.autoland:
            self.services["LAND"] = rospy.ServiceProxy("/uav_ctrl/land", Trigger)
        else:
            self.services["DISARM"] = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.servo = self.acks = None
        if cfg.release_enabled:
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
        with self.lock:
            framing = (self.core.phase in ("VISUAL", "COARSE") and msg.framing_valid
                       and 0 < msg.marker_mask < 15)
            if ready and (msg.valid or framing) and math.isfinite(msg.rms_px) and msg.rms_px >= 0:
                fix = Fix(msg.header.stamp.to_sec(), (c.x, c.y, c.z), msg.yaw, msg.marker_mask,
                          tuple(msg.framing_xy) if framing else ())
            self.core.observation(msg.station, ready, fix, *self.timing(msg), reason=msg.reason)

    def call_service(self, kind, phase):
        with self.lock:
            if self.core.phase != phase or rospy.is_shutdown():
                return
            if kind == "DISARM":
                if (self.disarm_sent or not self.core.offboard_disarm or phase != "LANDING"
                        or not self.core.disarm_allowed(time.monotonic(), rospy.Time.now().to_sec())):
                    self.core.fail("ground disarm interlocks changed before RPC")
                    return
                self.disarm_sent = True
                rospy.loginfo("[inlet] ON_GROUND height=%.4f m limit=%.3f m, request normal disarm",
                              self.core.pose[2] - self.core.guide.lock.center[2],
                              self.core.cfg.disarm_height_m)
        try:
            if kind == "DISARM":
                # Normal disarm only. The FCU keeps its own safety checks.
                reply = self.services[kind](value=False)
                ok = reply.success and reply.result == 0
                rospy.loginfo("[inlet] disarm ACK success=%s result=%d", reply.success, reply.result)
            else:
                ok = self.services[kind]().success
        except (rospy.ServiceException, rospy.ROSException, OSError) as exc:
            rospy.logerr("[inlet] %s service: %s", kind, exc)
            ok = False
        with self.lock:
            if kind in ("LAND", "DISARM"):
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
        elif kind == "REFERENCE":
            ns, (x, y, z, yaw) = data
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = rostime(ns), "map"
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
            if yaw is not None:
                msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            self.references.publish(msg)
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
            if not self.core.cfg.release_enabled or self.servo is None:
                raise RuntimeError("投放已禁用，拒绝舵机命令")
            rospy.loginfo("[inlet] send servo id=%d once, elapsed=%.3f s", data[0],
                          time.monotonic() - self.core.delay_at)
            self.servo.publish(Int32MultiArray(data=data))

    def run(self):
        phase = decision = None
        last_wait, last_report, last_track = (), -math.inf, -math.inf
        for service in self.services.values():
            service.wait_for_service(timeout=min(2., self.core.route.startup))
        while not rospy.is_shutdown():
            with self.lock:
                links = all(t.get_num_connections() for t in [self.poses, self.beats, self.velocity, self.references, *self.receipts])
                servo = (self.servo is not None and self.servo.get_num_connections() > 0
                         and self.acks.get_num_connections() == 1)
                now = time.monotonic()
                waiting = self.core.waiting_for_pilot
                command = self.core.tick(now, rospy.Time.now().to_nsec(), links, servo)
                if self.core.waiting_for_pilot and not waiting:
                    rospy.loginfo("[inlet] 系统就绪，等待遥控器解锁并切入 OFFBOARD")
                current = self.core.decision
                if current and (not decision or current.action != decision.action
                                or (self.core.phase in ("TRACK", "TOUCHDOWN") and now - last_track >= 1.)):
                    last_track = now
                    decision = self.core.decision
                    if decision.action == "ACQUIRED":
                        guide = self.core.guide
                        rospy.loginfo("[inlet] LOCK map=(%.4f, %.4f, %.4f) heading=%.2f deg frames=%d",
                                      *guide.lock.center, math.degrees(guide.lock.yaw), len(guide.samples))
                    detail = decision.detail
                    if current.reference:
                        detail = "speed=%.3f m/s ref_z=%.3f m samples=%d %s" % (
                            self.core.speed, current.reference[2], self.core.guide.nav_count, detail)
                    elif current.action == "TOUCHDOWN":
                        detail = "speed=%.3f m/s ground=%d" % (self.core.speed, self.core.landed_state)
                    rospy.loginfo("[inlet] %s error=%.4f m height=%.3f m yaw_error=%.2f deg %s",
                                  decision.action, decision.error, decision.height,
                                  math.degrees(decision.yaw_error), detail)
                if phase != self.core.phase:
                    phase = self.core.phase
                    rospy.loginfo("[inlet] phase=%s", phase)
                    self.status.publish(String(data=phase))
                    if phase == "TRACK":
                        rospy.loginfo("[inlet] 使用锁定坐标，结束二维码识别，POSE_REF 定高对准并限速下降")
                if phase == "WAIT" and now - self.core.start >= 0.5:
                    reasons = self.core.wait_reasons
                    if now - last_report >= (0.5 if reasons != last_wait else 5.0):
                        rospy.loginfo("[inlet] WAIT 未就绪项  %s", " | ".join(reasons))
                        last_wait, last_report = reasons, now
                if self.core.done:
                    brake = self.core.brake_on_failure(now, rospy.Time.now().to_nsec())
                    if brake and not rospy.is_shutdown():
                        self.dispatch(brake)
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
    parser.add_argument("--waypoints")
    parser.add_argument("--config")
    parser.add_argument("--vehicle")
    args = parser.parse_args()
    if args.physical != bool(args.vehicle):
        parser.error("仅实机需要 --vehicle 指定底座机体档案")
    config = config_path("mission.yaml", explicit=args.config)
    waypoints = config_path("waypoints.yaml", sim=args.sim, explicit=args.waypoints)
    print(f"[inlet] mission={config}  waypoints={waypoints}", flush=True)
    cfg = Settings.load(config)
    if args.sim and args.config is None:
        board = Board.load(config_path("board.yaml", sim=True))
        cfg = replace(cfg, station=board.station, physical_verified=False)
    if cfg.release_enabled:
        snapshot = Path(config).parent if args.sim and args.config else None
        profile = servo_profile(vehicle=args.vehicle, sim=args.sim, snapshot=snapshot)
        cfg = cfg.with_servo(profile)
    route = Route.load(waypoints)
    print("[inlet] " + cfg.landing_description, flush=True)
    print("[inlet] release_enabled=" + str(cfg.release_enabled).lower()
          + ("，降落上锁后延时投放" if cfg.release_enabled else "，降落上锁后结束，禁止投放"), flush=True)
    servo = check_graph(args.sim, cfg)
    if args.physical and cfg.release_enabled:
        bridge = rosgraph.Master("/inlet_preflight").getParam("/uav_servo_serial")
        if any(bridge.get(k) != v for k, v in profile.items()):
            raise ValueError("舵机桥接与任务的底座机体档案不一致")
    rospy.init_node("inlet_task", anonymous=True)
    return Adapter(route, cfg, servo, manual_start=args.physical).run()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        sys.exit("[inlet] 任务中止，请核实控制器、飞控和机构状态。%s" % exc)
