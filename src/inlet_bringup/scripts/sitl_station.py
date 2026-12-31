#!/usr/bin/env python3
"""Passive Gazebo camera checks, flight telemetry and isolated servo. Never publish target coordinates to the mission."""
import csv
import json
import math
import os
from pathlib import Path
import time
import threading

import cv2
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import DeleteModel, SetModelState
import message_filters
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
import numpy as np
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32, Int32MultiArray, String, Time

from inlet_mission.settings import Settings
from inlet_vision.geometry import rotation
from inlet_vision.msg import InletObservation


class Fixture:
    def __init__(self):
        if (os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11321"
                or rospy.get_param("/use_sim_time", False) is not True
                or rospy.get_param("/uav_ctrl_node/if_physical", True) is not False):
            raise ValueError("SITL-only fixture")
        self.output = Path(rospy.get_param("~result"))
        settings = Settings.load(self.output.with_name("mission.yaml"))
        self.release_enabled, self.autoland = settings.release_enabled, settings.autoland
        self.saw_auto_land = self.saw_armed_ground = False
        self.telemetry = csv.writer(self.output.with_name("flight.csv").open("w", newline="", buffering=1))
        self.telemetry.writerow(("stamp", "phase", "controller", "mode", "armed", "ground",
                                 "map_x", "map_y", "map_z", "true_x", "true_y", "true_height"))
        self.trace = self.output.with_name("tracking.csv").open("w", newline="", buffering=1)
        self.commands_file = self.output.with_name("velocity.csv").open("w", newline="", buffering=1)
        self.motion = csv.writer(self.commands_file)
        self.motion.writerow(("stamp", "vx", "vy", "vz", "yaw_rate", "phase", "vision_connected"))
        self.references = csv.writer(self.output.with_name("position.csv").open("w", newline="", buffering=1))
        self.references.writerow(("stamp", "x", "y", "z", "yaw", "phase", "vision_connected", "px", "py", "pz"))
        self.targets = csv.writer(self.output.with_name("setpoints.csv").open("w", newline="", buffering=1))
        self.targets.writerow(("stamp", "state", "mask", "x", "y", "z", "yaw", "yaw_rate", "vz", "actual_yaw"))
        self.rows = csv.writer(self.trace)
        self.rows.writerow(("stamp", "phase", "valid", "reason", "mask", "rms", "cx", "cy", "cz",
                            "yaw_deg", "px", "py", "pz", "true_x", "true_y", "true_z"))
        self.local = [0., 0., 0.]
        self.local_yaw = 0.
        self.deck = np.array(rospy.get_param("/inlet_sim/station/center_m"), dtype=float)
        self.center = self.deck + [0., 0., rospy.get_param("/inlet_sim/station/label_lift_m")]
        self.yaw = math.radians(rospy.get_param("/inlet_sim/station/yaw_deg"))
        self.profile = rospy.get_param("/inlet_sim/camera")
        self.visible = rospy.get_param("~visible", "UDLR")
        self.vehicle = rospy.get_param("~model")
        self.fault = rospy.get_param("~fault")
        self.bridge = CvBridge()
        self.model = self.fcu = self.ground = None
        self.controller = ""
        self.confirmed_at = None
        self.commands = 0
        self.goals, self.reached = [], set()
        self.velocity_commands = self.descent_commands = 0
        self.first_velocity_after = self.first_reference_after = None
        self.reference_count = 0
        self.previous_z = None
        self.phase = ""
        self.visual_after = None
        self.frames = self.good_frames = 0
        self.saved = {}
        self.camera = {}
        self.hidden_at = None
        self.rgb = message_filters.Subscriber("/iris/camera/rgb/image_raw", Image, queue_size=2,
                                               buff_size=2**24)
        self.info = message_filters.Subscriber("/iris/camera/rgb/camera_info", CameraInfo, queue_size=5)
        self.annotated = message_filters.Subscriber("/inlet/debug_image", Image, queue_size=2,
                                                     buff_size=2**24)
        self.fix = message_filters.Subscriber("/inlet/observation", InletObservation, queue_size=5)
        self.sync = message_filters.TimeSynchronizer([self.rgb, self.info, self.annotated, self.fix], 8)
        self.sync.registerCallback(self.capture)
        self.rgb.registerCallback(self.after_lock)
        # In landing-only runs keep a passive command counter but provide no ACK source.
        self.ack = (rospy.Publisher("/inlet_sim/servo/ack", Int32, queue_size=1)
                    if self.release_enabled else None)
        self.subs = [
            rospy.Subscriber("/gazebo/model_states", ModelStates, self.models, queue_size=1),
            rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self.position, queue_size=2),
            rospy.Subscriber("/inlet/observation", InletObservation, self.observe, queue_size=5),
            rospy.Subscriber("/mavros/state", State, self.state, queue_size=5),
            rospy.Subscriber("/mavros/extended_state", ExtendedState, self.extended, queue_size=5),
            rospy.Subscriber("/uav_ctrl/state", String, self.ctrl, queue_size=5),
            rospy.Subscriber("/uav_ctrl/cmd_vel", TwistStamped, self.velocity, queue_size=10),
            rospy.Subscriber("/uav_ctrl/cmd_pose_ref", PoseStamped, self.reference, queue_size=10),
            rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget, self.setpoint, queue_size=10),
            rospy.Subscriber("/uav_ctrl/cmd_pose", PoseStamped, self.goal, queue_size=10),
            rospy.Subscriber("/uav_ctrl/reached_stamp", Time, self.reach, queue_size=10),
            rospy.Subscriber("/inlet/phase", String, self.phase_change, queue_size=5),
            rospy.Subscriber("/inlet_sim/servo/command", Int32MultiArray, self.release, queue_size=5)]

    def capture(self, raw, info, debug, obs):
        # Only subscribe. Both RGB and calibration must come from Gazebo at this image stamp.
        callers = [m._connection_header["callerid"] for m in (raw, info)]
        width, height = self.profile["width"], self.profile["height"]
        if (callers != ["/gazebo", "/gazebo"] or raw.header.stamp.to_nsec() <= 0
                or raw.header.frame_id != info.header.frame_id
                or info.header.frame_id != "camera_optical_frame"
                or (raw.width, raw.height) != (width, height) or (info.width, info.height) != (width, height)
                or not all(abs(info.K[k] - self.profile["focal_px"]) < 0.1 for k in (0, 4))):
            rospy.logerr_throttle(2., "[inlet] camera source, dimensions, frame or K mismatch")
            return
        self.frames += 1
        if not self.camera:
            self.camera = dict(source=callers[0], info_source=callers[1], frame=info.header.frame_id,
                               width=width, height=height, K=list(info.K), D=list(info.D),
                               image=self.rgb.sub.resolved_name, info=self.info.sub.resolved_name)
            self.output.with_name("camera.json").write_text(json.dumps(self.camera, indent=2))
        if obs.valid and obs.marker_mask == 15 and self.phase in ("VISUAL", "COARSE"):
            self.good_frames += 1
        if self.phase in ("VISUAL", "COARSE"):
            if obs.framing_valid:
                key = "framing"
            else:
                key = "acquired" if obs.valid else "search"
        elif self.phase == "ROUTE" and obs.valid:
            key = "route"
        else:
            return
        score = bin(obs.marker_mask).count("1")
        if score <= self.saved.get(key, -1):
            return
        meta = dict(stamp_ns=raw.header.stamp.to_nsec(), phase=self.phase, valid=obs.valid,
                    mask=obs.marker_mask, reason=obs.reason, rms_px=obs.rms_px,
                    center=[obs.center.x, obs.center.y, obs.center.z], yaw_deg=math.degrees(obs.yaw))
        for suffix, image in (("raw", raw), ("debug", debug)):
            pixels = self.bridge.imgmsg_to_cv2(image, "bgr8")
            if not cv2.imwrite(str(self.output.with_name(key+"_"+suffix+".png")), pixels):
                raise OSError("Cannot save matched SITL camera frames")
        self.output.with_name(key+".json").write_text(json.dumps(meta, indent=2))
        self.saved[key] = score

    def after_lock(self, raw):
        # Only archive the independent Gazebo RGB stream. No decoder is running
        # after TRACK and the fixture never provides a target to the controller.
        if (self.phase != "TRACK" or not self.descent_commands or self.model is None
                or raw._connection_header["callerid"] != "/gazebo"):
            return
        stamp = raw.header.stamp.to_sec()
        height = float(self.model[1][2] - self.center[2])
        key = "low" if height < .73 else "descending"
        hidden = self.hidden_at
        if hidden is not None and stamp > hidden + .035 and "loss" not in self.saved:
            key = "loss"
        if key in self.saved:
            return
        pixels = self.bridge.imgmsg_to_cv2(raw, "bgr8")
        if not cv2.imwrite(str(self.output.with_name(key+"_raw.png")), pixels):
            raise OSError("Cannot save raw descent frame")
        meta = dict(stamp_ns=raw.header.stamp.to_nsec(), phase=self.phase, height=height, source="/gazebo")
        self.output.with_name(key+".json").write_text(json.dumps(meta, indent=2))
        self.saved[key] = 1

    def remove_labels(self):
        # Fault injection removes only the visual tiles, leaving physics and the live camera untouched.
        response = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)("inlet_labels")
        if not response.success:
            rospy.logerr("Label removal failed: %s", response.status_message)
        else:
            self.hidden_at = rospy.Time.now().to_sec()
            rospy.logwarn("Gazebo removed inlet_labels")

    def blink_labels(self):
        # Hide only the rendered QR plane under the deck, without touching the
        # collision model, image stream, estimator, or flight command topics.
        move = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        labels = ModelState(model_name="inlet_labels", reference_frame="world")
        labels.pose.position.x, labels.pose.position.y = self.center[:2]
        labels.pose.orientation.z = math.sin(self.yaw/2.)
        labels.pose.orientation.w = math.cos(self.yaw/2.)
        for offset in (-.1, 0.):
            labels.pose.position.z = self.center[2] + offset
            response = move(labels)
            if not response.success:
                rospy.logerr("Label movement failed: %s", response.status_message)
                return
            self.hidden_at = rospy.Time.now().to_sec() if offset else None
            if offset:
                rospy.sleep(.20)
        rospy.loginfo("Gazebo restored inlet_labels")

    def position(self, msg):
        p = msg.pose.position
        self.local = [p.x, p.y, p.z]
        q = msg.pose.orientation
        self.local_yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))

    def observe(self, msg):
        if self.model is not None:
            c = msg.center
            numbers = (msg.rms_px, c.x, c.y, c.z, math.degrees(msg.yaw), *self.local, *self.model[1])
            self.rows.writerow((msg.header.stamp.to_sec(), self.phase, int(msg.valid), msg.reason,
                                msg.marker_mask, *(round(x, 5) for x in numbers)))

    def models(self, msg):
        if self.vehicle in msg.name:
            p = msg.pose[msg.name.index(self.vehicle)]
            q = p.orientation
            self.model = (rospy.Time.now(), np.array([p.position.x, p.position.y, p.position.z]),
                          rotation([q.x, q.y, q.z, q.w]))

    def phase_change(self, msg):
        self.phase = msg.data
        if msg.data == "VISUAL" and self.visual_after is None:
            self.visual_after = len(self.reached)

    def goal(self, msg):
        p = msg.pose.position
        key = msg.header.stamp.to_nsec()
        if not self.goals or self.goals[-1][0] != key:
            self.goals.append((key, [p.x, p.y, p.z]))

    def velocity(self, msg):
        v = msg.twist.linear
        connected = self.fix.sub.get_num_connections() or self.annotated.sub.get_num_connections()
        self.motion.writerow((msg.header.stamp.to_sec(), v.x, v.y, v.z, msg.twist.angular.z,
                              self.phase, int(bool(connected))))
        if not self.velocity_commands:
            self.first_velocity_after = len(self.reached)
        self.velocity_commands += 1

    def setpoint(self, msg):
        p = msg.position
        self.targets.writerow((msg.header.stamp.to_sec(), self.controller, msg.type_mask,
                               p.x, p.y, p.z, msg.yaw, msg.yaw_rate, msg.velocity.z, self.local_yaw))

    def reference(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = 2*math.atan2(q.z, q.w) if q.w or q.z else ""
        connected = self.fix.sub.get_num_connections() or self.annotated.sub.get_num_connections()
        self.references.writerow((msg.header.stamp.to_sec(), p.x, p.y, p.z, yaw,
                                  self.phase, int(bool(connected)), *self.local))
        if not self.reference_count:
            self.first_reference_after = len(self.reached)
        self.reference_count += 1
        prev, self.previous_z = self.previous_z, p.z
        if yaw == "" and prev is not None and p.z < prev - 1e-6:
            self.descent_commands += 1
            if self.fault == "lost" and self.descent_commands == 1:
                threading.Thread(target=self.remove_labels, daemon=True).start()
            if self.fault == "blink" and self.descent_commands == 1:
                threading.Thread(target=self.blink_labels, daemon=True).start()

    def reach(self, msg):
        self.reached.add(msg.data.to_nsec())

    def state(self, msg):
        self.fcu = msg
        self.saw_auto_land |= msg.mode == "AUTO.LAND"
        self.confirm()

    def extended(self, msg):
        self.ground = msg.landed_state
        self.confirm()

    def ctrl(self, msg):
        self.controller = msg.data
        self.confirm()

    def confirm(self):
        if self.fcu and self.model is not None:
            # Keep both tracks for investigating drift after the detector exits.
            position = self.model[1]
            self.telemetry.writerow((rospy.Time.now().to_sec(), self.phase, self.controller, self.fcu.mode,
                                     int(self.fcu.armed), self.ground, *self.local,
                                     position[0], position[1], position[2]-self.center[2]))
            if (self.phase == "TOUCHDOWN" and self.fcu.armed and self.fcu.mode == "OFFBOARD"
                    and self.ground == ExtendedState.LANDED_STATE_ON_GROUND):
                self.saw_armed_ground = True
        terminal = "LANDED" if self.autoland else "DISARMED"
        if (self.controller == terminal and self.fcu is not None and self.fcu.connected
                and not self.fcu.armed and self.ground == ExtendedState.LANDED_STATE_ON_GROUND):
            if self.confirmed_at is None:
                self.confirmed_at = time.monotonic()
                if not self.release_enabled:
                    self.save_result([], None, None)
        else:
            self.confirmed_at = None

    def release(self, msg):
        self.commands += 1
        dt = None if self.confirmed_at is None else time.monotonic() - self.confirmed_at
        valid = (not msg.layout.dim and not msg.layout.data_offset and len(msg.data) in (4, 7)
                 and msg.data[0] > 0 and all(0 <= v <= 180 for v in msg.data[1:]))
        self.save_result(list(msg.data[1:]), dt, valid)
        if (self.ack is not None and self.model is not None and valid and dt is not None
                and self.commands == 1 and self.fault != "no_ack"):
            self.ack.publish(Int32(data=msg.data[0]))

    def save_result(self, angles, dt, valid):
        if self.model is None:
            return
        _, pos, r = self.model
        yaw = math.atan2(r[1, 0], r[0, 0])
        result = dict(fault=self.fault, velocity_commands=self.velocity_commands, descent_commands=self.descent_commands,
                      reference_count=self.reference_count, first_reference_after=self.first_reference_after,
                      first_velocity_after=self.first_velocity_after, commands=self.commands, ground_delay_s=dt, protocol_ok=valid,
                      waypoint_count_at_visual=self.visual_after, goals=[p for _, p in self.goals],
                      reached=len(self.reached), angles_deg=angles, release_enabled=self.release_enabled,
                      camera=self.camera, synchronized_frames=self.frames, valid_visual_frames=self.good_frames,
                      airframe='iris_downward_depth_camera', deck_xyz=self.deck.tolist(),
                      board_xyz=self.center.tolist(), base_xyz=pos.tolist(),
                      error_xy_m=float(np.linalg.norm(pos[:2] - self.center[:2])),
                      yaw_error_deg=math.degrees(math.atan2(math.sin(yaw-self.yaw), math.cos(yaw-self.yaw))),
                      autoland=self.autoland, saw_auto_land=self.saw_auto_land, saw_armed_ground=self.saw_armed_ground,
                      controller=self.controller, armed=self.fcu.armed if self.fcu else None,
                      ground=self.ground, markers=self.visible, vehicle=self.vehicle)
        self.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")


if __name__ == "__main__":
    rospy.init_node("inlet_sitl_station")
    cv2.setNumThreads(1)
    fixture = Fixture()
    rospy.spin()
