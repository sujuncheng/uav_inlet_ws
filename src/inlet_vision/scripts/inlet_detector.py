#!/usr/bin/env python3
"""ROS adapter. No flight or actuator publishers belong in this process."""
import threading
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
import message_filters
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import tf2_ros

from inlet_vision.board import Board
from inlet_vision.config_paths import config_path
from inlet_vision.decode import detect
from inlet_vision.geometry import Camera, PoseHistory, estimate, framing_target, rotation
from inlet_vision.msg import InletObservation
from inlet_vision.overlay import draw


def xyz(v):
    return [v.x, v.y, v.z]


def quat(v):
    return [v.x, v.y, v.z, v.w]


class Detector:
    def __init__(self):
        path = config_path("board.yaml", explicit=rospy.get_param("~board_file", "") or None)
        self.board = Board.load(path)
        # Do not turn an inferred path into a persistent override on the next rosrun.
        rospy.set_param("~resolved_board_file", str(path))
        rospy.loginfo("[inlet] board=%s  station=%s", path, self.board.station)
        self.frame = rospy.get_param("~optical_frame", "camera_optical_frame")
        self.bridge = CvBridge()
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf)
        self.condition = threading.Condition()
        self.history = PoseHistory()
        self.pending = None
        self.last_stamp = 0
        self.phase = 'MONITOR'
        self.stop_requested = False
        self.stage = rospy.Subscriber('/inlet/phase', String, self.on_phase, queue_size=1)
        self.output = rospy.Publisher("/inlet/observation", InletObservation, queue_size=2)
        self.debug = rospy.Publisher("/inlet/debug_image", Image, queue_size=1)
        self.poses = rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                                      self.pose_cb, queue_size=20, tcp_nodelay=True)
        self.image = message_filters.Subscriber("/usb_cam/image_raw", Image, queue_size=1,
                                                buff_size=2**24)
        self.info = message_filters.Subscriber("/usb_cam/camera_info", CameraInfo, queue_size=4)
        self.sync = message_filters.TimeSynchronizer([self.image, self.info], 5)
        self.sync.registerCallback(self.enqueue)

    def on_phase(self, msg):
        with self.condition:
            self.phase = msg.data[:12]
            # PAUSING/RESUMING can also lead to COARSE. Only TRACK guarantees
            # a complete lock on both paths. Let the main thread shut ROS down.
            if msg.data == "TRACK":
                self.stop_requested = True
                self.pending = None
                self.condition.notify_all()

    def pose_cb(self, msg):
        if msg.header.frame_id != "map":
            return
        with self.condition:
            try:
                if self.history.add(msg.header.stamp.to_sec(), xyz(msg.pose.position),
                                    quat(msg.pose.orientation)):
                    self.condition.notify_all()
            except ValueError:
                rospy.logwarn_throttle(2, "[vision] invalid orientation")

    def enqueue(self, img, info):
        # Do not block the camera transport while processing another frame.
        with self.condition:
            stamp = img.header.stamp.to_nsec()
            if not self.stop_requested and stamp > self.last_stamp:
                self.pending = (img, info)
                self.last_stamp = stamp
                self.condition.notify_all()

    def camera(self, img, info):
        if (not self.frame or img.header.frame_id != self.frame or info.header.frame_id != self.frame
                or (img.width, img.height) != (info.width, info.height)):
            raise ValueError("frame/resolution mismatch")
        stamp = img.header.stamp
        transform = self.tf.lookup_transform("base_link", self.frame, stamp).transform
        deadline = time.monotonic() + 0.12
        with self.condition:
            pose = self.history.at(stamp.to_sec())
            while pose is None and time.monotonic() < deadline and not rospy.is_shutdown():
                self.condition.wait(timeout=0.01)
                pose = self.history.at(stamp.to_sec())
        if pose is None:
            raise ValueError("no synchronized map pose")
        p, r = pose
        return Camera((img.width, img.height), info.K, info.D, info.distortion_model,
                      p + r @ xyz(transform.translation), r @ rotation(quat(transform.rotation))), p

    def process(self, img, info):
        msg = InletObservation()
        msg.header.stamp = img.header.stamp
        msg.header.frame_id = "map"
        msg.station = self.board.station
        image, markers, result = None, [], None
        try:
            age = (rospy.Time.now() - msg.header.stamp).to_sec()
            if not -0.05 <= age < 0.35:
                raise ValueError("stale image")
            camera, body_xyz = self.camera(img, info)
            image = self.bridge.imgmsg_to_cv2(img, desired_encoding="bgr8")
            # Avoid extra work on the way to the station. Small tags may only
            # decode in the second sampling even when the first read was empty.
            markers = detect(image, self.board, retry_empty=self.phase in ("VISUAL", "COARSE"))
            msg.camera_ready = True
            result = estimate(self.board, camera, markers, allow_framing=True)
            msg.center.x, msg.center.y, msg.center.z = result.center
            msg.marker_mask, msg.yaw, msg.rms_px = result.mask, result.yaw, result.rms
            count = bin(result.mask).count("1")
            msg.valid = count >= self.board.min_codes
            if count < 4:
                msg.framing_xy = framing_target(camera, body_xyz, result).tolist()
                msg.framing_valid = True
            if not msg.valid:
                msg.reason = "framing only (%d codes)" % count
        except (ValueError, CvBridgeError, cv2.error, tf2_ros.LookupException,
                tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as exc:
            msg.reason = str(exc)[:160]
            if not msg.camera_ready:
                rospy.logwarn_throttle(2, "[vision] %s", msg.reason)
        if self.stop_requested:
            return
        self.output.publish(msg)
        if image is not None and self.debug.get_num_connections():
            overlay = draw(image, self.board, camera, markers, result, msg.reason, self.phase)
            out = self.bridge.cv2_to_imgmsg(overlay, "bgr8")
            out.header = img.header
            self.debug.publish(out)

    def run(self):
        while not rospy.is_shutdown():
            with self.condition:
                if self.stop_requested:
                    break
                if self.pending is None:
                    self.condition.wait(timeout=0.1)
                    continue
                pair, self.pending = self.pending, None
            self.process(*pair)
        if self.stop_requested:
            rospy.loginfo("[inlet] TRACK, map target locked, stopping inlet_detector")
            rospy.signal_shutdown("landing target locked")


if __name__ == "__main__":
    rospy.init_node("inlet_detector")
    cv2.setNumThreads(1)
    Detector().run()
