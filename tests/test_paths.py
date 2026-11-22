"""Offline path storage, cancellation and one-step execution regressions."""
import os
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import motion_library as paths


class Server:
    def __init__(self):
        self.operations = {}

    def tool(self):
        def attach(fn):
            self.operations[fn.__name__] = fn
            return fn
        return attach


class PathsTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        env = patch.dict(os.environ, ARMROBOT_PATH_LIBRARY=folder.name)
        env.start()
        self.addCleanup(env.stop)
        server = Server()
        self.ops = server.operations
        self.session = SimpleNamespace(generation=1, pipe=object(), lock=threading.RLock())
        paths.register(server, self.session)
        self.mode = 0
        self.codes = [0.0] * 6
        self.old = False
        self.moving = False
        self.ops.update(sdk_read=MagicMock(side_effect=self.read),
                        sdk_move_pose=MagicMock(side_effect=self.pose),
                        sdk_plan_joint_target=MagicMock(return_value={"plan_id": "plan"}),
                        sdk_apply_joint_target=MagicMock(return_value={"state": "submitted", "target_frames": 3}),
                        sdk_target_feedback=MagicMock(return_value={"arrival_verified": False}))
        self.points = [dict(mode="J", values=[2, 3, -5, 0, 0, 0], speed_percent=5),
                       dict(mode="L", values=[100, 5, 25, 0, 0, 5], speed_percent=7)]

    def read(self, operation):
        now = time.monotonic()
        if operation == "GetArmStatus":
            return {"result": {"arm_status": {"ctrl_mode": 1, "mode_feed": {"value": self.mode},
                    "arm_status": 0, "err_code": 0, "motion_status": int(self.moving)}}, "status_monotonic": now}
        if operation == "GetArmJointMsgs":
            return {"result": {"joint_state": {f"joint_{i}": int(v * 1000) for i, v in enumerate(self.points[0]["values"], 1)}},
                    "axis_group_monotonic": [now] * 3}
        axes = dict(zip((a + "_axis" for a in paths.AXES), [int(v * 1000) for v in self.codes]))
        return {"result": {"end_pose": axes}, "axis_group_monotonic": [now, now - (10 if self.old else 0), now]}

    def pose(self, *, pose_mm_deg, mode, speed_percent, execute):
        if execute:
            self.mode = 0 if mode == "point" else 2
        return {"preview": not execute, "ok": execute}

    def start(self, points=None, repeat=1):
        r = self.ops["path_save"]("trial", self.points if points is None else points)
        return self.ops["path_start"]("trial", r["revision"], repeat)["run_id"]

    def test_json_revision_and_preview(self):
        r = self.ops["path_save"]("drawing", self.points)
        with self.assertRaisesRegex(ValueError, "revision"):
            self.ops["path_save"]("drawing", self.points[:1])
        self.assertEqual(self.ops["path_list"]()["paths"][0]["revision"], r["revision"])
        data = self.ops["path_preview"]("drawing", 2)
        self.assertEqual((len(data["points"]), data["total_steps"]), (2, 4))
        self.ops["sdk_move_pose"].assert_called_once()
        self.assertFalse(self.ops["sdk_move_pose"].call_args.kwargs["execute"])
        self.ops["sdk_apply_joint_target"].assert_not_called()
        new = self.ops["path_save"]("drawing", self.points[:1], r["revision"])
        self.assertNotEqual(r["revision"], new["revision"])
        with self.assertRaisesRegex(ValueError, "revision"):
            self.ops["path_start"]("drawing", r["revision"])

    def test_order_freshness_and_numeric_arrival(self):
        run = self.start()
        self.assertEqual(self.ops["path_advance"](run, 1)["phase"], "awaiting_feedback")
        for n in (1, 2):
            with self.assertRaises(ValueError):
                self.ops["path_advance"](run, n)
        self.assertEqual(self.ops["path_feedback"](run)["phase"], "awaiting_feedback")
        self.ops["sdk_target_feedback"].return_value = {"arrival_verified": True}
        self.assertEqual(self.ops["path_feedback"](run)["next_step"], 2)
        self.ops["sdk_target_feedback"].return_value = {"arrival_verified": False}
        with self.assertRaisesRegex(RuntimeError, "previous"):
            self.ops["path_advance"](run, 2)
        self.ops["sdk_target_feedback"].return_value = {"arrival_verified": True}
        self.ops["path_advance"](run, 2)
        self.assertFalse(self.ops["path_feedback"](run)["last_feedback"]["arrival_verified"])
        self.codes = self.points[1]["values"]
        self.old = True
        self.assertFalse(self.ops["path_feedback"](run)["last_feedback"]["arrival_verified"])
        self.old = False
        self.moving = True
        self.assertFalse(self.ops["path_feedback"](run)["last_feedback"]["arrival_verified"])
        self.moving = False
        self.assertEqual(self.ops["path_feedback"](run)["phase"], "complete")
        self.ops["sdk_apply_joint_target"].assert_called_once()
        self.assertEqual(sum(c.kwargs["execute"] for c in self.ops["sdk_move_pose"].call_args_list), 1)

    def test_uncertain_dispatch_and_generation(self):
        run = self.start(self.points[1:])
        self.ops["sdk_move_pose"].side_effect = None
        self.ops["sdk_move_pose"].return_value = {"ok": False, "error": "lost acknowledgement"}
        self.assertEqual(self.ops["path_advance"](run, 1)["phase"], "outcome_unknown")
        with self.assertRaises(ValueError):
            self.ops["path_advance"](run, 1)
        self.mode = 2
        self.codes = self.points[1]["values"]
        report = self.ops["path_feedback"](run)
        self.assertFalse(report["last_feedback"]["arrival_verified"])
        self.assertTrue(report["last_feedback"]["at_target_reading"])
        self.session.generation += 1
        self.assertEqual(self.ops["path_feedback"](run)["phase"], "cancelled")

    def test_cancel_and_single_active_run(self):
        run = self.start(repeat=3)
        r = self.ops["path_preview"]("trial")["revision"]
        with self.assertRaisesRegex(RuntimeError, "active"):
            self.ops["path_start"]("trial", r)
        self.ops["path_advance"](run, 1)
        self.session.cancel_path_run("stop")
        self.assertEqual(self.ops["path_feedback"](run)["reason"], "stop")
        with self.assertRaises(ValueError):
            self.ops["path_advance"](run, 2)
        next_run = self.ops["path_start"]("trial", r)["run_id"]
        self.assertNotEqual(run, next_run)
        self.assertEqual(self.ops["path_cancel"](next_run)["phase"], "cancelled")
        self.ops["sdk_apply_joint_target"].assert_called_once()

    def test_duplicate_joint_point_is_observed_without_dispatch(self):
        run = self.start(self.points[:1], repeat=2)
        self.ops["sdk_plan_joint_target"].side_effect = ValueError("Rounded target already matches measured position")
        self.assertEqual(self.ops["path_advance"](run, 1)["phase"], "ready")
        self.assertEqual(self.ops["path_advance"](run, 2)["phase"], "complete")
        self.ops["sdk_apply_joint_target"].assert_not_called()

    def test_capture_device_teaching_waypoint(self):
        self.assertEqual(self.ops["path_capture_point"]("J", 5)["point"], self.points[0])
        self.codes = self.points[1]["values"]
        self.assertEqual(self.ops["path_capture_point"]("L", 7)["point"], self.points[1])
        self.old = True
        with self.assertRaisesRegex(ValueError, "fresh"):
            self.ops["path_capture_point"]("P", 7)
        self.ops["sdk_apply_joint_target"].assert_not_called()
        self.ops["sdk_move_pose"].assert_not_called()

    def test_drawing_multistroke_plane_mapping_and_saved_preview(self):
        strokes = [[(0, 0), (1, 4)], [(10, 20), (13, 28)]]
        normal = {"XY": [0, 0, 1], "XZ": [0, -1, 0], "YZ": [1, 0, 0]}
        last = {"XY": [11, 24, 30], "XZ": [11, 20, 34], "YZ": [10, 21, 34]}
        for plane in normal:
            with self.subTest(plane=plane):
                origin = [10, 20, 30]
                drawing = self.ops["path_drawing"](strokes, plane, origin, [0, 45, -90], 5, 8, plane)
                pts = [p["values"] for p in drawing["points"]]
                self.assertEqual(pts[1], origin + [0, 45, -90])
                self.assertEqual(pts[2][:3], last[plane])
                for start, contact in ((0, 1), (3, 2), (4, 5), (7, 6)):
                    self.assertEqual([a-b for a, b in zip(pts[start][:3], pts[contact][:3])],
                                     [5 * v for v in normal[plane]])
                self.assertEqual(drawing["normal_xyz"], normal[plane])
                self.assertEqual(drawing["stroke_steps"][1], {"approach": 5, "pen_down": 6,
                                                               "last_contact": 7, "pen_up": 8})
                preview = self.ops["path_preview"](plane)
                self.assertEqual(drawing["points"], preview["points"])
                self.assertEqual(drawing["revision"], preview["revision"])
        self.assertTrue(all(not c.kwargs["execute"] for c in self.ops["sdk_move_pose"].call_args_list))
        self.ops["sdk_apply_joint_target"].assert_not_called()

    def test_drawing_bounds_and_quantization_before_saving(self):
        for strokes, height in (([[(0, 0), (0.0001, 0)]], 4),
                                ([[(0, 0), (1, 1)]], 0.5001),
                                ([[(0, 0), (3e9, 2)]], 4),
                                ([[(0, 0), (1, 1)]] * 257, 4)):
            with self.assertRaises(ValueError):
                self.ops["path_drawing"](strokes, "XY", [0, 0, 5], [0, 0, 0], height, 4, "bounds")
        self.assertEqual(self.ops["path_list"]()["paths"], [])
        self.ops["sdk_move_pose"].assert_not_called()

    def test_deleting_named_revision_preserves_active_run_snapshot(self):
        run = self.start()
        revision = self.ops["path_preview"]("trial")["revision"]
        with self.assertRaisesRegex(ValueError, "revision"):
            self.ops["path_delete"]("trial", "older")
        self.assertTrue(self.ops["path_delete"]("trial", revision)["deleted"])
        self.assertEqual(self.ops["path_list"]()["paths"], [])
        self.assertEqual(self.ops["path_feedback"](run)["revision"], revision)


if __name__ == "__main__":
    unittest.main()
