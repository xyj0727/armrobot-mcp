"""ROS target paths tested entirely with simulated PiPER telemetry and publication."""

import math
import os
import time
import unittest
from unittest.mock import patch

import ros_targets as targets


class TargetTests(unittest.TestCase):
    def setUp(self):
        self.start = [10.0, 30.0, -50.0, 4.0, -5.0, 40.0]
        self.angles = self.start.copy()
        self.status = {"ctrl_mode": 1, "arm_status": 0, "motion_status": 0, "err_code": 0}
        self.stamp = time.time_ns() - 10**8
        self.state_names = None
        targets._plans.clear()
        for ctx in (patch.dict(os.environ, ARMROBOT_CONTROL_BACKEND="ros"),
                    patch.object(targets.ros, "_call", side_effect=self.read)):
            ctx.start()
            self.addCleanup(ctx.stop)
        publish = patch.object(targets.ros, "_publish", return_value={"published_once": True})
        self.publish = publish.start()
        self.addCleanup(publish.stop)

    def read(self, distro, op, *, name, type):
        self.assertEqual(op, "read")
        if name.endswith("/arm_status"):
            return {"message": self.status.copy()}
        self.assertTrue(name.endswith("/joint_states_single"))
        names = ([f"joint{i}" for i in range(1, 7)] + ["gripper"]
                 if distro == "noetic" else [f"joint{i}" for i in range(7)])
        names = self.state_names or names
        positions = [v * targets.FEEDBACK_RAD_PER_DEG for v in self.angles] + [0.035]
        self.stamp += 10**6
        seconds, nanos = divmod(self.stamp, 10**9)
        stamp = ({"secs": seconds, "nsecs": nanos} if distro == "noetic"
                 else {"sec": seconds, "nanosec": nanos})
        return {"message": {"header": {"stamp": stamp}, "name": names[::-1], "position": positions[::-1]}}

    def test_both_driver_conversions_and_unspecified_joint_hold(self):
        for distro in ("noetic", "foxy"):
            with self.subTest(distro=distro):
                self.angles = self.start.copy()
                width = None if distro == "noetic" else 0.022
                result = targets.ros_plan_joint_target(distro, {"J3": 15}, 17, True, width)
                self.assertEqual(result["target_deg"]["J3"], -35)
                for i in (1, 2, 4, 5, 6):
                    self.assertEqual(result["target_deg"][f"J{i}"], self.start[i - 1])
                token = result["plan_id"]
                self.assertTrue(targets.ros_apply_joint_target(token)["published_once"])
                data = self.publish.call_args.args[3]
                self.assertEqual(data["velocity"], [0] * 6 + [17])
                factor = math.pi / 180 if distro == "noetic" else 1000 / 57324.840764
                self.assertAlmostEqual(data["position"][2], -35 * factor)
                self.assertEqual(len(data["position"]), 6 if distro == "noetic" else 7)
                if distro == "foxy":
                    self.assertEqual(data["position"][6], width)
                self.assertFalse(targets.ros_target_feedback(token)["at_joint_target"])
                self.angles[2] = -35.0
                self.assertTrue(targets.ros_target_feedback(token)["at_joint_target"])
                self.status["motion_status"] = 1
                self.assertFalse(targets.ros_target_feedback(token)["at_joint_target"])
                self.status["motion_status"] = 0
                with self.assertRaises(ValueError):
                    targets.ros_apply_joint_target(token)
        self.assertEqual(self.publish.call_count, 2)

    def test_reject_unsafe_or_incomplete_plan(self):
        with self.assertRaisesRegex(ValueError, "gripper"):
            targets.ros_plan_joint_target("foxy", {"J1": 1}, 5)
        with self.assertRaisesRegex(ValueError, "exceeds"):
            targets.ros_plan_joint_target("noetic", {"J3": 45}, 5)
        self.status["arm_status"] = 2
        with self.assertRaisesRegex(RuntimeError, "stationary"):
            targets.ros_plan_joint_target("noetic", {"J1": 1}, 5)
        self.status["arm_status"] = 0
        for names in (["joint0"] * 7, [f"bad{i}" for i in range(7)]):
            self.state_names = names
            with self.assertRaises(ValueError):
                targets.ros_plan_joint_target("noetic", {"J1": 1}, 5)
        self.publish.assert_not_called()

    def test_plan_revalidated_before_publishing(self):
        for scenario in ("moved", "stale", "expired", "fault", "routing", "frozen"):
            with self.subTest(scenario=scenario):
                self.angles = self.start.copy()
                self.stamp = time.time_ns() - 10**8
                self.status["err_code"] = 0
                token = targets.ros_plan_joint_target("noetic", {"J1": 15}, 5)["plan_id"]
                if scenario == "moved":
                    self.angles[5] += 1
                elif scenario == "stale":
                    self.stamp -= 10 * 10**9
                elif scenario == "expired":
                    targets._plans[token].expires -= 130
                elif scenario == "fault":
                    self.status["err_code"] = 2
                elif scenario == "routing":
                    targets._plans[token].route = ("wrong",)
                elif scenario == "frozen":
                    self.stamp -= 10**6
                with self.assertRaises((ValueError, RuntimeError)):
                    targets.ros_apply_joint_target(token)
        self.publish.assert_not_called()

    def test_unknown_outcome_never_retries(self):
        token = targets.ros_plan_joint_target("noetic", {"J5": 22}, 5)["plan_id"]
        self.publish.side_effect = RuntimeError("timeout")
        with self.assertRaisesRegex(RuntimeError, "timeout"):
            targets.ros_apply_joint_target(token)
        with self.assertRaises(ValueError):
            targets.ros_apply_joint_target(token)
        self.assertEqual(targets.ros_target_feedback(token)["submission"], "outcome_unknown")
        self.publish.assert_called_once()

    def test_feedback_ignores_dead_or_old_samples(self):
        token = targets.ros_plan_joint_target("noetic", {"J1": 13}, 5)["plan_id"]
        with patch.dict(os.environ, ARMROBOT_CONTROL_BACKEND="none"), self.assertRaises(RuntimeError):
            targets.ros_apply_joint_target(token)
        self.publish.assert_not_called()
        targets.ros_apply_joint_target(token)
        self.stamp -= 10**6
        with self.assertRaisesRegex(RuntimeError, "newer"):
            targets.ros_target_feedback(token)


if __name__ == "__main__":
    unittest.main()
