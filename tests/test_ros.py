"""Offline ROS command and transport regression tests."""

import os
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import ros_backend as ros
import ros_worker as worker


class ToolSet(dict):
    def tool(self):
        def register(fn):
            self[fn.__name__] = fn
            return fn

        return register


class RosTests(unittest.TestCase):
    def setUp(self):
        self.tools = ToolSet()
        ros.register(self.tools)

    def test_branch_differences(self):
        self.assertEqual(len(self.tools["ros_catalog"]("noetic")["launch_files"]), 39)
        self.assertEqual(len(self.tools["ros_catalog"]("foxy")["launch_files"]), 3)
        with patch.object(ros, "_call", return_value={}) as call:
            for distro, pose_type in (("noetic", "PoseStamped"), ("foxy", "Pose")):
                self.tools["ros_feedback"](distro, "end_pose")
                self.assertEqual(call.call_args.kwargs["type"], "geometry_msgs/" + pose_type)
            self.tools["ros_command_joints"]("noetic", [0.0] * 6, 5)
            data = call.call_args.kwargs["data"]
            self.assertEqual(len(data["position"]), 6)
            self.assertEqual(data["velocity"], [0] * 6 + [5])
            with self.assertRaises(ValueError):
                self.tools["ros_command_joints"]("foxy", [0.0] * 6, 5)
            with self.assertRaises(ValueError):
                self.tools["ros_command_pose"]("noetic", [0.0] * 6, 0.02, "pin_pos_cmd")
            self.assertEqual(call.call_count, 3)

    def test_launch_and_ownership(self):
        entry = "piper/start_single_piper.launch.py"
        self.assertIn("auto_enable:=false", ros._launch_command("foxy", entry, {}))
        with self.assertRaises(ValueError):
            ros._launch_command("foxy", entry, {"can_port": "$(env HOME)"})
        with self.assertRaises(ValueError):
            ros._launch_command("noetic", "piper_with_gripper_moveit/run_benchmark_ompl.launch", {})
        with (
            patch.dict(os.environ, ARMROBOT_CONTROL_BACKEND="none"),
            patch.object(ros, "_launch_args") as args,
        ):
            for fn, params in (
                ("ros_launch", ("foxy", entry)),
                ("ros_enable", ("foxy", True)),
                ("ros_driver_parameter", ("foxy", "auto_enable", True)),
                ("ros_run_pinocchio", ()),
            ):
                with self.subTest(fn=fn), self.assertRaises(RuntimeError):
                    self.tools[fn](*params)
            args.assert_not_called()

    def test_direct_motion_preflight(self):
        with self.assertRaises(RuntimeError):
            worker.check_motion_status(
                SimpleNamespace(ctrl_mode=1, arm_status=0, motion_status=1, err_code=0)
            )
        with self.assertRaises(RuntimeError):
            worker.check_subscribers(
                "/a/piper_ctrl_single_node", ["/a/piper_ctrl_single_node", "/b/piper_ctrl_single_node"]
            )

    def test_native_transport(self):
        class Msg:
            __slots__ = ("data",)

            def __init__(self):
                self.data = True

        for distro in ("noetic", "foxy"):
            with self.subTest(distro=distro):
                mocks = {
                    k: MagicMock()
                    for k in (
                        "rosgraph",
                        "roslib",
                        "roslib.message",
                        "genpy",
                        "genpy.message",
                        "rosidl_runtime_py",
                        "rosidl_runtime_py.utilities",
                        "rosidl_runtime_py.set_message",
                        "rospy",
                        "rclpy",
                    )
                }
                r1 = mocks["rospy"]
                r1.wait_for_message.return_value = Msg()
                r1.ServiceProxy.return_value.return_value = Msg()
                r1.Publisher.return_value.get_num_connections.return_value = 1
                node = mocks["rclpy"].create_node.return_value
                node.create_subscription.side_effect = lambda cls, name, cb, qos: cb(Msg())
                node.create_publisher.return_value.get_subscription_count.return_value = 1
                node.create_client.return_value.call_async.return_value.result.return_value = Msg()
                with patch.dict(sys.modules, mocks), patch.object(worker, "time") as clock:
                    clock.monotonic.side_effect = iter(range(50))
                    invoke = worker.noetic if distro == "noetic" else worker.foxy
                    req = dict(
                        op="read", name="/arm_status", type="piper_msgs/PiperStatusMsg", timeout=5
                    )
                    self.assertEqual(invoke(req), {"message": {"data": True}})
                    req.update(
                        op="publish", name="/enable_flag", type="std_msgs/Bool", data={"data": False}
                    )
                    self.assertTrue(invoke(req)["published_once"])
                    pub = (
                        r1.Publisher.return_value
                        if distro == "noetic"
                        else node.create_publisher.return_value
                    )
                    pub.publish.assert_called_once()
                    req.update(
                        op="service",
                        name="/enable_srv",
                        type="piper_msgs/Enable",
                        data={"enable_request": False},
                    )
                    self.assertEqual(invoke(req), {"service_response": {"data": True}})


if __name__ == "__main__":
    unittest.main()
