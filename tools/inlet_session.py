"""Own the launchers we start. The base platform retains its disarm interlock."""
import os
import signal
import subprocess
import time
from urllib.parse import urlsplit


def controller_missing(pubs, subs, services, *, autoland):
    # The controller publishes ready=false until the pilot switches to OFFBOARD.
    # Wait for the interfaces here, and leave their live values to inlet_task.
    node = "/uav_ctrl_node"
    missing = [name for name in ("/mavros/setpoint_raw/local", "/uav_ctrl/state", "/uav_ctrl/ready")
               if pubs.get(name) != [node]]
    if node not in subs.get("/uav_ctrl/cmd_pose_ref", []):
        missing.append("/uav_ctrl/cmd_pose_ref")
    required = {"/uav_ctrl/hover": node, "/uav_ctrl/resume": node}
    if autoland:
        required["/uav_ctrl/land"] = node
    else:
        required["/mavros/cmd/arming"] = "/mavros"
        missing.extend(name for name in ("/mavros/state", "/mavros/extended_state")
                       if pubs.get(name) != ["/mavros"])
    missing.extend(name for name, owner in required.items() if services.get(name) != [owner])
    return missing


def sensors_missing(cam, pubs, subs, *, flight=False, release=False):
    expected = {cam.image: "/uav_cam_node", cam.info: "/uav_cam_node"}
    if flight:
        expected["/inlet/observation"] = "/inlet_detector"
    if release:
        expected["/uav_servo/ack"] = "/uav_servo_serial"
    missing = [topic for topic, owner in expected.items() if pubs.get(topic) != [owner]]
    if release and subs.get("/uav_servo/command") != ["/uav_servo_serial"]:
        missing.append("/uav_servo/command")
    return missing


class Session:
    def __init__(self):
        self.children = {}
        self.handlers = {}
        self.request = None
        self.master = None

    def _interrupt(self, signum, _frame):
        self.request = signum

    def __enter__(self):
        import rosgraph
        uri = urlsplit(os.environ.get("ROS_MASTER_URI", "http://localhost:11311"))
        if uri.port == 11321 or os.getenv("ROS_NAMESPACE", "").strip("/"):
            raise RuntimeError("请使用实机 ROS Master 和根命名空间，禁止连接仿真端口 11321")
        self.master = rosgraph.Master("/inlet_launcher")
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            self.handlers[sig] = signal.signal(sig, self._interrupt)
        return self

    def _graph(self):
        try:
            state = self.master.getSystemState()
            if self.master.hasParam("/use_sim_time") and self.master.getParam("/use_sim_time") is not False:
                raise RuntimeError("ROS Master 启用了仿真时钟，拒绝启动设备")
            return tuple(map(dict, state))
        except ConnectionRefusedError:
            return None  # The first roslaunch will own a new master.

    def _check_free(self, cam, *, physical=False, release=False):
        graph = self._graph()
        if not graph:
            return
        pubs, subs, services = graph
        occupied = {"/uav_cam_node", "/inlet_preview", "/inlet_detector"}
        topics = {cam.image, cam.info, "/inlet/observation", "/inlet/debug_image", "/inlet/phase"}
        if physical:
            occupied.update(("/uav_ctrl_node", "/mavros", "/waypoint_demo"))
            topics.update(("/mavros/setpoint_raw/local", "/uav_ctrl/cmd_pose",
                           "/uav_ctrl/cmd_pose_ref", "/uav_ctrl/cmd_vel", "/uav_ctrl/goal_heartbeat"))
        if release:
            occupied.add("/uav_servo_serial")
            topics.update(("/uav_servo/command", "/uav_servo/ack"))
            if subs.get("/uav_servo/command"):
                raise RuntimeError("已存在舵机命令接收端，拒绝重复接入")
        nodes = {n for group in (pubs, subs, services) for names in group.values() for n in names}
        conflicts = (occupied & nodes) | {t for t in topics if pubs.get(t)}
        if conflicts:
            raise RuntimeError("已有节点或话题占用，未启动设备 " + ", ".join(sorted(conflicts)))

    def ensure_live(self):
        if self.request:
            raise KeyboardInterrupt
        for name, proc in self.children.items():
            code = proc.poll()
            if code is not None:
                raise RuntimeError(f"{name} 提前退出，退出码 {code}，请检查上方日志")

    def _start(self, name, command):
        self.ensure_live()
        # In particular, never let the terminal broadcast Ctrl+C to MAVROS or the
        # controller. Only the platform script can decide whether to stop them.
        proc = subprocess.Popen(command, start_new_session=True, stdin=subprocess.DEVNULL)
        self.children[name] = proc
        return proc

    def _wait_for(self, name, missing, timeout):
        deadline = time.monotonic() + timeout
        report = time.monotonic() + 3.
        while True:
            self.ensure_live()
            graph = self._graph()
            blockers = missing(*graph) if graph else ["ROS Master"]
            if not blockers:
                return
            now = time.monotonic()
            if now >= deadline:
                raise RuntimeError(f"{name} 启动超时，未就绪 " + ", ".join(blockers))
            if now >= report:
                print(f"[inlet] 等待{name} " + ", ".join(blockers))
                report = now + 5.
            time.sleep(.15)

    def start_preview(self, cam, command):
        self._check_free(cam)
        self._start("相机", command)
        self._wait_for("相机", lambda pubs, subs, _: sensors_missing(cam, pubs, subs), 20.)

    def run_physical(self, cam, plan):
        self._check_free(cam, physical=True, release=plan.release)
        print("[inlet] 1/3 启动 base 通信、雷达定位和控制器。请保持锁桨，等待 inlet 就绪提示。")
        self._start("base", plan.base)
        self._wait_for("底座", lambda *graph: controller_missing(*graph, autoland=plan.autoland), plan.startup)
        # roslaunch --wait would otherwise wait forever on a bare rosmaster,
        # even if all of the controller topics were already registered.
        if not self.master.hasParam("/run_id"):
            raise RuntimeError("ROS Master 缺少 /run_id，请检查底座的 roscore")
        if self.master.getParam("/uav_ctrl_node/if_physical") is not True:
            raise RuntimeError("底座控制器未处于实机模式")
        print("[inlet] 2/3 启动相机和识别" + ("、舵机桥接" if plan.release else ""))
        self._start("传感器", plan.sensors)
        self._wait_for("传感器", lambda pubs, subs, _: sensors_missing(
            cam, pubs, subs, flight=True, release=plan.release), plan.startup)
        print("[inlet] 3/3 启动任务，检查实时数据与控制连接")
        task = self._start("任务", plan.task)
        # After handoff the task itself owns flight fault handling. In particular
        # a detector exit after LOCK is expected and must not abort descent.
        while task.poll() is None:
            if self.request:
                raise KeyboardInterrupt
            time.sleep(.1)
        return task.returncode

    def __exit__(self, *_):
        try:
            for name, proc in reversed(self.children.items()):
                if proc.poll() is not None:
                    continue
                if name == "base":
                    print("[inlet] 由 base 核实飞控上锁状态后关闭控制器、定位和通信。")
                sig = self.request if name == "base" and self.request else signal.SIGINT
                proc.send_signal(sig)
                retry = time.monotonic() + 6.
                if name == "base":
                    self.request = None
                while proc.poll() is None:
                    if name != "base" and time.monotonic() >= retry:
                        print(f"[inlet] {name} 尚未退出，向本次启动的进程发送 TERM")
                        proc.terminate()
                        retry = float("inf")
                    if name == "base" and self.request:
                        # If the FCU is armed or unreachable, base keeps running.
                        # A second operator request asks it to check a fresh heartbeat.
                        proc.send_signal(self.request)
                        self.request = None
                    time.sleep(.1)
        finally:
            for sig, handler in self.handlers.items():
                signal.signal(sig, handler)
