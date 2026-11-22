"""PiPER command-only stdio MCP. All device I/O goes through SDK/CAN or native ROS."""

from __future__ import annotations

import asyncio
import inspect
from functools import wraps

from mcp.server.fastmcp import FastMCP

import device_actions
import motion_library
import ros_backend
import ros_targets
import sdk_backend
import utilities


class ArmServer(FastMCP):
    def __init__(self):
        super().__init__(
            "PiPER",
            instructions=(
                "Translate operator requests into typed PiPER SDK/CAN or ROS commands. "
                "Use backend_status and arm_actions to discover the direct interface. "
                "For relative joints and specified speeds use the plan, apply, and numeric feedback tools. "
                "Preview requests never authorize execution. Never repeat an uncertain dispatch."
            ),
        )
        self.operations = {}

    def add_tool(self, fn, *args, **kwargs):
        # A blocking read must not monopolize the MCP event loop.
        @wraps(fn)
        async def invoke(**params):
            return await asyncio.to_thread(fn, **params)

        invoke.__signature__ = inspect.signature(fn, eval_str=True)
        super().add_tool(invoke, *args, **kwargs)
        self.operations[fn.__name__] = fn


def build_server():
    server = ArmServer()
    session = sdk_backend.register(server)
    for backend in (utilities, ros_backend, ros_targets):
        backend.register(server)
    device_actions.register(server, session)
    motion_library.register(server, session)
    return server


if __name__ == "__main__":
    build_server().run(transport="stdio")
