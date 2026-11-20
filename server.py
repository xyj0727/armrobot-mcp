from __future__ import annotations

import json
from io import BytesIO
import os
from pathlib import Path
import subprocess
from typing import Annotated, Literal

from mcp.server.fastmcp import FastMCP, Image
from PIL import ImageGrab
from pydantic import Field

server = FastMCP("ArmRobotUA")
bridge = Path(__file__).with_name("bridge.ps1")
powershell = Path(os.environ["SystemRoot"]) / "System32/WindowsPowerShell/v1.0/powershell.exe"


def call(action: str, *args: str) -> dict:
    command = [str(powershell), "-NoProfile", "-NonInteractive", "-ExecutionPolicy", "Bypass",
               "-File", str(bridge), "-Action", action, *args]
    try:
        result = subprocess.run(command, capture_output=True, timeout=25,
                                creationflags=subprocess.CREATE_NO_WINDOW)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("UI response timed out. Inspect state before any further command.") from exc
    if result.returncode:
        detail = result.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError(detail or "ArmRobotUA UI request failed.")
    return json.loads(result.stdout.decode("utf-8-sig"))


@server.tool()
def read_state() -> dict:
    """Read current ArmRobotUA display: joint and rotation angles (degrees), XYZ (mm), speed and actual status bar. Disconnected feedback may be stale."""
    return call("state")


@server.tool()
def window_snapshot() -> Image:
    """Capture only the identified ArmRobotUA window. The 3D viewport may depend on the graphics driver."""
    screenshot = ImageGrab.grab(window=call("window")["hwnd"])
    if not screenshot.width or not screenshot.height or screenshot.getbbox() is None:
        raise RuntimeError("Window capture is empty. Restore ArmRobotUA and retry.")
    screenshot.thumbnail((1600, 1200))
    buffer = BytesIO()
    screenshot.save(buffer, format="PNG")
    return Image(data=buffer.getvalue(), format="png")


@server.tool()
def restore_3d_view() -> dict:
    """Invoke the 3D camera view reset in ArmRobotUA. This only changes the displayed view."""
    return call("view")


@server.tool()
def set_speed(percent: Annotated[int, Field(ge=1, le=100)]) -> dict:
    """Set the speed percentage on the terminal and check its readback."""
    return call("speed", "-Number", str(percent))


@server.tool()
def enable_arm() -> dict:
    """Physically energize the arm. Use on explicit operator request with a clear workspace, in stationary CAN joint mode at 1–5% speed."""
    return call("enable")


@server.tool()
def jog_joint_once(joint: Annotated[int, Field(ge=1, le=6)],
                   direction: Literal["plus", "reduce"]) -> dict:
    """Invoke a single physical joint +/- button. Travel depends on ArmRobotUA. Do not use for a specified angular distance. Review actual feedback after invocation. Never automatically repeat."""
    return call("jog", "-Number", str(joint), "-Direction", direction)


@server.tool()
def request_software_stop() -> dict:
    """Invoke the terminal's red stop button. A successful UI invocation does not confirm a physical stop. Use the on-site emergency stop for emergencies."""
    return call("stop")


if __name__ == "__main__":
    server.run(transport="stdio")
