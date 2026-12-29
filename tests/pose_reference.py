"""Exercise the actual base binary in an isolated ROS graph with synthetic telemetry."""
import math
import os
import socket
import time

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from std_msgs.msg import String
from std_srvs.srv import Trigger


def wait(predicate, timeout=4.):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(.015)
    raise AssertionError(("controller did not reach expected condition", modes[-4:]))


def pose(x=0., z=1., heading=0., frame="map"):
    msg = PoseStamped()
    msg.header.stamp, msg.header.frame_id = rospy.Time.now(), frame
    msg.pose.position.x, msg.pose.position.z = x, z
    if heading is not None:
        msg.pose.orientation.w = math.cos(.5*heading)
        msg.pose.orientation.z = math.sin(.5*heading)
    return msg


def telemetry(_):
    msg = State(connected=True, armed=True, mode=fcu_mode)
    msg.header.stamp = rospy.Time.now()
    state.publish(msg)
    position.publish(pose())
    msg = TwistStamped()
    msg.header.stamp = rospy.Time.now()
    speed.publish(msg)


def publish(name, kind):
    return rospy.Publisher(name, kind, queue_size=2)


if os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11432" or socket.if_nameindex() != [(1, "lo")]:
    raise RuntimeError("Use bash tests/run_reference.sh in a private loopback namespace")
rospy.init_node("check_pose_reference")
fcu_mode = "OFFBOARD"
modes, targets = [], []
state = publish("/mavros/state", State)
position = publish("/mavros/local_position/pose", PoseStamped)
speed = publish("/mavros/local_position/velocity_local", TwistStamped)
ref = publish("/uav_ctrl/cmd_pose_ref", PoseStamped)
goal = publish("/uav_ctrl/cmd_pose", PoseStamped)
vel = publish("/uav_ctrl/cmd_vel", TwistStamped)
status = rospy.Subscriber("/uav_ctrl/state", String, lambda m: modes.append(m.data))
raw = rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget, targets.append)
timer = rospy.Timer(rospy.Duration(.025), telemetry)
wait(lambda: ref.get_num_connections() and targets and modes[-1:] == ["HOVER"], 7)
old = pose(.1)
old.header.stamp -= rospy.Duration(1.)
for bad in (old, pose(.1, frame="body"), pose(.26), pose(-.65), pose(float("nan"))):
    ref.publish(bad)
    time.sleep(.07)
assert "POSE_REF" not in modes
for _ in range(8):
    ref.publish(pose(.09, heading=.12))
    time.sleep(.05)
wait(lambda: modes[-1] == "POSE_REF" and abs(targets[-1].position.x-.09) < 1e-6)
assert abs(targets[-1].yaw-.12) < 1e-4
assert targets[-1].type_mask & PositionTarget.IGNORE_YAW_RATE
# Discrete goals, stale references and velocity may not interrupt this stream.
goal.publish(pose(-.1))
velocity = TwistStamped()
velocity.header.stamp = rospy.Time.now()
vel.publish(velocity)
ref.publish(old)
time.sleep(.09)
assert modes[-1] == "POSE_REF"
for _ in range(7):
    ref.publish(pose(.09, z=.94, heading=None))
    time.sleep(.04)
last = targets[-1]
assert last.type_mask & PositionTarget.IGNORE_YAW and last.yaw_rate == 0.
assert not (last.type_mask & (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ))
assert abs(last.position.z-.94) < 1e-4 and modes[-1] == "POSE_REF"
wait(lambda: modes[-1] == "HOVER", 1.)
wait(lambda: targets[-1].position.z == 1. and targets[-1].position.x == 0.)
assert rospy.ServiceProxy("/uav_ctrl/hover", Trigger)().success
ref.publish(pose(.1))
wait(lambda: modes[-1] == "PAUSED")
assert rospy.ServiceProxy("/uav_ctrl/resume", Trigger)().success
wait(lambda: modes[-1] == "HOVER")
ref.publish(pose(.1))
wait(lambda: modes[-1] == "POSE_REF")
fcu_mode = "POSCTL"
wait(lambda: modes[-1] == "RELEASED")
assert not rospy.ServiceProxy("/uav_ctrl/land", Trigger)().success
print("PASS position, bounds, exclusive modes, no yaw target, watchdog, pause, pilot takeover")
