"""Verify unit conversion and exact command sequence without opening a CAN device."""

import os
import threading
import unittest
from unittest.mock import patch

import sdk_motion as motion


class ToolSet(dict):
    def tool(self):
        def register(fn):
            self[fn.__name__] = fn
            return fn

        return register


class FakeSession:
    def __init__(self):
        self.lock = threading.RLock()
        self.calls = []
        self.mode = 1
        self.stamp = 50.0
        self.receive_status = True
        self.faulty = False
        self.fail_marker = None

    def call(self, name, args):
        self.calls.append((name, args))
        if name == "GetArmStatus":
            self.stamp += 0.02
            return {
                "age_seconds": 0.01,
                "result": {
                    "time_stamp": self.stamp,
                    "arm_status": {
                        "ctrl_mode": {"value": 1},
                        "arm_status": {"value": 0},
                        "motion_status": {"value": 0},
                        "mode_feed": {"value": self.mode},
                        "err_code": 0,
                    },
                },
            }
        if name == "GetArmLowSpdInfoMsgs":
            return {
                "individual_drive_age_seconds": {f"J{i}": 0.02 for i in range(1, 7)},
                "result": {
                    f"motor_{i}": {"foc_status_code": 0x42 if self.faulty and i == 6 else 0x40}
                    for i in range(1, 7)
                },
            }
        if name == "GetSDKGripperRangeParam":
            return {"result": [0.0, 0.07]}
        if name == "MotionCtrl_2" and self.receive_status:
            self.mode = args["move_mode"]
        if name == "MoveCAxisUpdateCtrl" and args["instruction_num"] == self.fail_marker:
            raise RuntimeError("CAN transport error")
        return {
            "operation": name,
            "frames_sent": 3 if name == "EndPoseCtrl" else 1,
            "device_outcome_verified": False,
        }

    def writes(self):
        return [(name, args) for name, args in self.calls if not name.startswith("Get")]


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.session = FakeSession()
        self.tools = ToolSet()
        motion.register(self.tools, self.session)
        patcher = patch.dict(os.environ, ARMROBOT_SDK_PROTOCOL="v2", ARMROBOT_SDK_CHANNEL="virtual", ARMROBOT_SDK_BUS="virtual")
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_pose_preview_units_and_three_protocols(self):
        for protocol in ("legacy", "v2", "v3"):
            r = self.tools["sdk_move_pose"](
                [156.125, -0.002, 123.333, 12.345, -17.167, 0], "linear", 5, protocol=protocol
            )
            self.assertTrue(r["preview"])
            self.assertEqual(r["steps"][0]["arguments"]["move_mode"], 2)
            self.assertEqual(r["steps"][0]["arguments"]["move_spd_rate_ctrl"], 5)
            self.assertEqual(
                r["steps"][1]["arguments"],
                {"X": 156125, "Y": -2, "Z": 123333, "RX": 12345, "RY": -17167, "RZ": 0},
            )
        self.assertEqual(self.session.calls, [])

    def test_arc_order_and_partial_dispatch(self):
        poses = ([10.001, 1, 2, 0, 0, 0], [20, 4, 7, 0, 0, 0], [30, 5, 2, 0, 12, 0])
        result = self.tools["sdk_move_arc"](*poses, 5, execute=True)
        self.assertTrue(result["ok"])
        self.assertEqual(result["frames_sent"], 14)
        writes = self.session.writes()
        self.assertEqual(
            [n for n, _ in writes],
            [
                "MotionCtrl_2",
                "EndPoseCtrl",
                "MoveCAxisUpdateCtrl",
                "EndPoseCtrl",
                "MoveCAxisUpdateCtrl",
                "EndPoseCtrl",
                "MoveCAxisUpdateCtrl",
                "MotionCtrl_2",
            ],
        )
        self.assertEqual(
            [p["instruction_num"] for n, p in writes if n == "MoveCAxisUpdateCtrl"], [1, 2, 3]
        )
        self.session.fail_marker = 2
        self.session.calls.clear()
        r = self.tools["sdk_move_arc"](*poses, 5, execute=True)
        self.assertFalse(r["ok"])
        self.assertEqual(r["failed_step"], 5)
        self.assertEqual(r["failed_step_delivery"], "unknown")
        self.assertEqual(len(r["completed"]), 4)
        self.assertEqual(len(self.session.writes()), 5)

    def test_validate_entire_arc_and_drivers_before_write(self):
        site = '{"X":[0,20000],"Y":[0,50000],"Z":[0,50000],"RX":[-180000,180000],"RY":[-180000,180000],"RZ":[-180000,180000]}'
        with patch.dict(os.environ, ARMROBOT_SDK_CARTESIAN_LIMITS=site), self.assertRaises(ValueError):
            self.tools["sdk_move_arc"]([1, 2, 0, 0, 0, 0], [2, 3, 0, 0, 0], [21, 4, 0, 0, 0, 0], 4, True)
        with self.assertRaises(ValueError):
            self.tools["sdk_move_arc"]([0] * 6, [1, 1, 1, 0, 0, 0], [2, 2, 2, 0, 0, 0], 5, True)
        self.assertEqual(self.session.calls, [])
        self.session.faulty = True
        with self.assertRaises(RuntimeError):
            self.tools["sdk_move_pose"]([0] * 6, "point", 4, True)
        self.assertEqual(self.session.writes(), [])

    def test_failed_mode_check_has_no_pose_write(self):
        self.session.receive_status = False
        with patch.object(motion.time, "monotonic", side_effect=[1, 3]):
            r = self.tools["sdk_move_pose"]([0] * 6, "linear", 10, True)
        self.assertFalse(r["ok"])
        self.assertEqual(r["phase"], "feedback_before_write")
        self.assertEqual(r["failed_step_delivery"], "not_sent")
        self.assertEqual([n for n, _ in self.session.writes()], ["MotionCtrl_2"])

    def test_gripper_width_torque_and_runtime_limits(self):
        with self.assertRaises(ValueError):
            self.tools["sdk_gripper"](71, 0.5, True)
        with self.assertRaises(ValueError):
            self.tools["sdk_gripper"](0, 5.001, True)
        self.assertEqual(self.session.writes(), [])
        r = self.tools["sdk_gripper"](33.124, 1.234, True)
        self.assertEqual(r["frames_sent"], 1)
        self.assertEqual(
            self.session.writes(),
            [
                (
                    "GripperCtrl",
                    {"gripper_angle": 33124, "gripper_effort": 1234, "gripper_code": 1, "set_zero": 0},
                )
            ],
        )


if __name__ == "__main__":
    unittest.main()
