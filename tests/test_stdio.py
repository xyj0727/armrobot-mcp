"""Real stdio client, offline calls only. Optional ARMROBOT_CODEX_REGISTRATION=1 tests the installed command."""

import asyncio
import json
import math
import os
import subprocess
import sys
import unittest
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


class StdioTests(unittest.IsolatedAsyncioTestCase):
    async def test_server_from_client(self):
        script = Path(__file__).resolve().parents[1] / "server.py"
        command, args = sys.executable, ["-B", "-X", "utf8", str(script)]
        if os.getenv("ARMROBOT_CODEX_REGISTRATION") == "1":
            entry = json.loads(
                await asyncio.to_thread(subprocess.check_output, ["codex", "mcp", "get", "armrobot", "--json"], encoding="utf-8")
            )
            self.assertTrue(entry["enabled"])
            cfg = entry["transport"]
            self.assertEqual(cfg["type"], "stdio")
            command, args = cfg["command"], cfg["args"]
        params = StdioServerParameters(
            command=command, args=args, env={"ARMROBOT_CONTROL_BACKEND": "none"}
        )
        async with stdio_client(params) as (read, write), ClientSession(read, write) as session:
            await session.initialize()
            listed = (await session.list_tools()).tools
            names = {t.name for t in listed}
            self.assertEqual(len(names), len(listed))
            required = {
                "backend_status",
                "read_state",
                "sdk_drive",
                "request_software_stop",
                "sdk_plan_joint_target",
                "sdk_apply_joint_target",
                "sdk_target_feedback",
                "sdk_teaching",
                "sdk_offset_pose",
                "sdk_move_pose",
                "sdk_move_arc",
                "sdk_gripper",
                "sdk_catalog",
                "sdk_call",
                "sdk_read",
                "ros_catalog",
                "ros_command_joints",
                "ros_launch",
                "piper_orientation",
                "piper_forward_kinematics",
            }
            self.assertTrue(required <= names, required - names)
            self.assertFalse(
                any(n.startswith("gui_") or n in {"window_snapshot", "jog_joint_once"} for n in names)
            )

            async def call(name, **data):
                response = await session.call_tool(name, data)
                self.assertFalse(response.isError, response.content)
                return response.structuredContent or json.loads(response.content[0].text)

            status = await call("backend_status")
            self.assertEqual(status["control_backend"], "none")
            actions = await session.call_tool("arm_actions", {"search": "圆弧"})
            self.assertFalse(actions.isError)
            self.assertIn("sdk_move_arc", str(actions.content))
            counts = {}
            for protocol in ("legacy", "v2", "v3"):
                c = await call("sdk_catalog", protocol=protocol)
                counts[protocol] = sum(map(len, c["operations"].values()))
                self.assertIn("JointCtrl", c["operations"]["command"])
            preview = await call(
                "sdk_call", operation="JointCtrl", arguments={f"joint_{i}": 0 for i in range(1, 7)}
            )
            self.assertTrue(preview["preview"])
            teaching = await call("sdk_teaching", action="play")
            self.assertTrue(teaching["preview"])
            self.assertEqual(teaching["arguments"]["grag_teach_ctrl"], 3)
            drive = await call("sdk_drive", enabled=False, joint=3)
            self.assertEqual(drive["arguments"]["motor_num"], 3)
            self.assertEqual(drive["operation"], "DisableArm")
            virtual = await call(
                "sdk_configure_connection", protocol="v2", bus="virtual", channel="armrobot-test"
            )
            self.assertEqual(virtual["bus"], "virtual")
            self.assertFalse(virtual["connection_open"])
            opened = await call("sdk_open")
            self.assertEqual(opened["bus"], "virtual")
            direct_state = await call("read_state")
            self.assertEqual(direct_state["joints_deg"]["values"], [None] * 6)
            self.assertEqual(direct_state["pose_mm_deg"]["values"], [None] * 6)
            await call("sdk_close")
            launch_counts = {}
            for distro in ("noetic", "foxy"):
                c = await call("ros_catalog", distro=distro)
                launch_counts[distro] = len(c["launch_files"])
                self.assertIn("enable_srv", c["services"])
            self.assertEqual(launch_counts, {"noetic": 39, "foxy": 3})
            q = (await call("piper_orientation", value=[0, 0, 90], source="rpy_deg"))["xyzw"]
            self.assertAlmostEqual(q[2], math.sqrt(0.5))
            rpy = (await call("piper_orientation", value=q, source="quaternion_xyzw"))["rpy_deg"]
            self.assertAlmostEqual(rpy[2], 90)
            fk = await call("piper_forward_kinematics", joints_deg=[0] * 6)
            self.assertEqual(len(fk["links"]), 6)
            self.assertEqual(fk["links"][-1], fk["flange"])
            # Both requests are rejected before reaching any transport.
            rejected = await session.call_tool("sdk_apply_joint_target", {"plan_id": "offline-test"})
            self.assertTrue(rejected.isError)
            invalid = await session.call_tool("sdk_drive", {"joint": 0, "enabled": True})
            self.assertTrue(invalid.isError)
            print(f"stdio tools={len(names)}, SDK entries={counts}, ROS launch files={launch_counts}")


if __name__ == "__main__":
    unittest.main()
