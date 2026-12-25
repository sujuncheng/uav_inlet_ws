#!/usr/bin/env python3
"""Offer a single start signal inside the private Gazebo graph, before controller startup."""
import os
import sys
import threading
import time

from mavros_msgs.msg import ExtendedState, State
import rospy
from std_srvs.srv import Trigger, TriggerResponse


class StartGate:
    def __init__(self):
        self.lock = threading.Lock()
        self.requested = threading.Event()
        self.connected = self.grounded = float("-inf")
        self.state = rospy.Subscriber("/mavros/state", State, self.on_state, queue_size=1)
        self.ground = rospy.Subscriber("/mavros/extended_state", ExtendedState, self.on_ground, queue_size=1)

    def on_state(self, state):
        self.connected = time.monotonic() if state.connected and not state.armed else float("-inf")

    def on_ground(self, state):
        self.grounded = time.monotonic() if state.landed_state == ExtendedState.LANDED_STATE_ON_GROUND else float("-inf")

    def ready(self):
        return time.monotonic() - min(self.connected, self.grounded) < 3.

    def start(self, _request):
        with self.lock:
            if self.requested.is_set():
                return TriggerResponse(False, "Start already accepted for this run")
            if rospy.is_shutdown() or not self.ready():
                return TriggerResponse(False, "SITL must be running, connected, on ground and disarmed")
            self.requested.set()
            return TriggerResponse(True, "SITL mission start accepted")


def main(launch):
    if os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11321":
        sys.exit("需要隔离的 SITL ROS Master")
    rospy.init_node("inlet_sim_start")
    if (rospy.get_param("/use_sim_time", False) is not True
            or rospy.get_param("/uav_ctrl_node/if_physical", True) is not False):
        sys.exit("拒绝在非仿真环境中等待启动")
    gate = StartGate()
    deadline = time.monotonic() + 45.
    while not gate.ready():
        os.kill(launch, 0)
        if rospy.is_shutdown() or time.monotonic() >= deadline:
            sys.exit("未确认仿真飞控已连接、落地且锁桨")
        time.sleep(.1)
    service = rospy.Service("/inlet_sim/start", Trigger, gate.start)
    print("[SITL] 等待启动，飞机已锁桨。开始录制后，在本工作空间另开终端执行")
    print("  bash start_sim.sh --start    # rosservice call /inlet_sim/start")
    while not gate.requested.wait(.25):
        os.kill(launch, 0)
        if rospy.is_shutdown():
            return 1
    service.shutdown()
    os.kill(launch, 0)
    if rospy.is_shutdown():
        return 1
    print("[SITL] 已收到启动信号，启动控制器和任务")
    return 0


if __name__ == "__main__":
    sys.exit(main(int(sys.argv[1])))
