"""Exercise the real task adapter against an in-memory ROS graph. Never open ROS sockets."""
from dataclasses import replace
import importlib.util
import os
from pathlib import Path
import sys
import threading
import xml.etree.ElementTree as ET
from unittest import TestCase
from unittest.mock import Mock, patch

from inlet_mission.mission import Command
from inlet_mission.settings import Route, Settings, servo_profile


ROOT = Path(__file__).resolve().parents[1] / "src/inlet_mission"


class StartupTest(TestCase):
    def setUp(self):
        modules = {key: Mock() for key in (
            "rospy", "rosgraph", "geometry_msgs.msg", "mavros_msgs.msg", "mavros_msgs.srv", "std_msgs.msg",
            "std_srvs.srv", "inlet_vision.msg")}
        spec = importlib.util.spec_from_file_location("offline_inlet_task", ROOT / "scripts/inlet_task.py")
        self.task = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(self.task)
        env = patch.dict(os.environ, ROS_MASTER_URI="http://localhost:11311")
        env.start()
        self.addCleanup(env.stop)
        self.cfg = replace(Settings.load(ROOT / "config/mission.yaml"), physical_verified=True).with_servo(
            servo_profile(sim=True))
        self.route = Route([(0., 0., 1., None)], "map", 5., 10., 20.)
        graph = self.task.rosgraph.Master.return_value
        graph.hasParam.return_value = False
        graph.getParam.side_effect = {"/uav_ctrl_node/if_physical": True,
                                      "/uav_ctrl_node/goal_heartbeat_timeout": 1.}.__getitem__
        self.pubs = {"/mavros/setpoint_raw/local": ["/uav_ctrl_node"],
                     "/inlet/observation": ["/inlet_detector"]}
        self.subs = {"/uav_ctrl/cmd_pose_ref": ["/uav_ctrl_node"]}
        graph.getSystemState.return_value = (self.pubs, self.subs, {})

    def test_missing_stream_support_and_competing_publisher_block_startup(self):
        cfg = replace(self.cfg, release_enabled=False)
        self.subs["/uav_ctrl/cmd_pose_ref"] = ["/monitor"]
        with self.assertRaisesRegex(ValueError, "base 缺少"):
            self.task.check_graph(False, cfg)
        self.subs["/uav_ctrl/cmd_pose_ref"].append("/uav_ctrl_node")
        self.pubs["/uav_ctrl/cmd_pose_ref"] = ["/competitor"]
        with self.assertRaisesRegex(ValueError, "另有控制源"):
            self.task.check_graph(False, cfg)
        self.task.rospy.Publisher.assert_not_called()

    def test_full_mission_preflight_requires_both_servo_endpoints(self):
        with self.assertRaisesRegex(ValueError, r"/uav_servo/command.*?/uav_servo/ack"):
            self.task.check_graph(False, self.cfg)
        self.subs["/uav_servo/command"] = ["/bridge"]
        with self.assertRaisesRegex(ValueError, "/uav_servo/ack"):
            self.task.check_graph(False, self.cfg)
        self.pubs["/uav_servo/ack"] = ["/bridge", "/duplicate"]
        with self.assertRaisesRegex(ValueError, "/uav_servo/ack"):
            self.task.check_graph(False, self.cfg)
        self.task.rospy.Publisher.assert_not_called()
        self.pubs["/uav_servo/ack"] = ["/bridge"]
        prefix = self.task.check_graph(False, self.cfg)
        adapter = self.task.Adapter(self.route, self.cfg, prefix)
        self.assertIsNotNone(adapter.servo)
        self.assertIsNotNone(adapter.acks)

    def test_confirmed_ground_uses_normal_disarm_only(self):
        cfg = replace(self.cfg, release_enabled=False, autoland=False)
        with self.assertRaisesRegex(ValueError, "/mavros/cmd/arming"):
            self.task.check_graph(False, cfg)
        services = {"/mavros/cmd/arming": ["/mavros"]}
        self.task.rosgraph.Master.return_value.getSystemState.return_value = (self.pubs, self.subs, services)
        self.pubs.update({"/mavros/state": ["/mavros"], "/mavros/extended_state": ["/mavros", "/other"]})
        with self.assertRaisesRegex(ValueError, "extended_state"):
            self.task.check_graph(False, cfg)
        self.pubs["/mavros/extended_state"] = ["/mavros"]
        prefix = self.task.check_graph(False, cfg)
        self.task.rospy.is_shutdown.return_value = False
        adapter = self.task.Adapter(self.route, cfg, prefix)
        self.assertNotIn("LAND", adapter.services)
        rpc = adapter.services["DISARM"] = Mock(return_value=Mock(success=True, result=0))
        core = adapter.core = Mock(phase="LANDING", offboard_disarm=True,
                                   pose=(0., 0., .58, 0., 0.), cfg=cfg)
        core.guide.lock.center = (0., 0., .4)
        core.disarm_allowed.return_value = False
        adapter.call_service("DISARM", "LANDING")
        rpc.assert_not_called()
        core.fail.assert_called_once()
        core.disarm_allowed.return_value = True
        adapter.call_service("DISARM", "LANDING")
        rpc.assert_called_once_with(value=False)
        self.assertIs(core.land_response.call_args.args[0], True)
        adapter.call_service("DISARM", "LANDING")
        rpc.assert_called_once_with(value=False)
        adapter = self.task.Adapter(self.route, cfg, prefix)
        adapter.services["DISARM"] = rpc
        adapter.core = core
        rpc.return_value.result = 2
        adapter.call_service("DISARM", "LANDING")
        self.assertIs(core.land_response.call_args.args[0], False)

    def test_landing_only_advertises_no_servo_topics_or_commands(self):
        cfg = replace(self.cfg, release_enabled=False)
        prefix = self.task.check_graph(False, cfg)
        adapter = self.task.Adapter(self.route, cfg, prefix)
        for factory in (self.task.rospy.Publisher, self.task.rospy.Subscriber):
            self.assertFalse(any(call.args[0].startswith("/uav_servo/") for call in factory.call_args_list))
        with self.assertRaisesRegex(RuntimeError, "投放已禁用"):
            adapter.dispatch(Command("RELEASE", [1, 90, 90, 90]))
        self.task.rospy.Publisher.return_value.publish.assert_not_called()
        with self.assertRaisesRegex(ValueError, "physical_verified"):
            self.task.check_graph(False, replace(cfg, physical_verified=False))
        del self.pubs["/inlet/observation"]
        with self.assertRaisesRegex(ValueError, "vision"):
            self.task.check_graph(False, cfg)


class VisionLifecycleTest(TestCase):
    def test_tracker_exit_does_not_terminate_other_nodes_or_require_a_frame(self):
        modules = {key: Mock() for key in (
            "rospy", "geometry_msgs.msg", "std_msgs.msg", "sensor_msgs.msg", "message_filters",
            "tf2_ros", "cv_bridge", "inlet_vision.msg")}
        spec = importlib.util.spec_from_file_location(
            "offline_inlet_detector", ROOT.parent / "inlet_vision/scripts/inlet_detector.py")
        detector = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(detector)
        node = detector.Detector.__new__(detector.Detector)
        node.condition = threading.Condition()
        node.pending = (object(), object())
        node.last_stamp, node.stop_requested = 0, False
        node.process = Mock()
        for phase in ("WAIT", "ROUTE", "VISUAL", "PAUSING", "RESUMING", "COARSE"):
            node.on_phase(Mock(data=phase))
            self.assertFalse(node.stop_requested)
            self.assertIsNotNone(node.pending)
        node.on_phase(Mock(data="TRACK"))
        self.assertTrue(node.stop_requested)
        self.assertIsNone(node.pending)
        image = Mock()
        image.header.stamp.to_nsec.return_value = 1
        node.enqueue(image, None)
        self.assertIsNone(node.pending)
        detector.rospy.is_shutdown.return_value = False
        node.run()
        node.process.assert_not_called()
        detector.rospy.signal_shutdown.assert_called_once()
        launch = ET.parse(ROOT.parent / "inlet_bringup/launch/vision.launch")
        item = launch.find("./node[@name='inlet_detector']")
        self.assertIsNotNone(item)
        for attr in ("required", "respawn"):
            self.assertEqual(item.get(attr, "false"), "false")
