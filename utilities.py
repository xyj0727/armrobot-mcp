"""Offline kinematics and typed SocketCAN setup tools."""

from __future__ import annotations

import json
import math
import os
import platform
import shutil
import subprocess
import sys
from importlib import metadata, util
from pathlib import Path
from typing import Annotated, Literal

from pydantic import Field

from control_owner import owner, require_owner

Scalar = Annotated[float, Field(allow_inf_nan=False)]
Interface = Annotated[str, Field(pattern=r"^[a-zA-Z][a-zA-Z0-9_.-]{0,14}$")]
Six = Annotated[list[Scalar], Field(min_length=6, max_length=6)]


def installed(package: str) -> str | None:
    try:
        return metadata.version(package)
    except metadata.PackageNotFoundError:
        return None


def run_ip(*args: str) -> str:
    if sys.platform != "linux" or not shutil.which("ip"):
        raise RuntimeError(
            "Requires a Linux SocketCAN host with iproute2, in the MCP process namespace."
        )
    proc = subprocess.run(
        ["ip", *args], capture_output=True, text=True, timeout=10, stdin=subprocess.DEVNULL, check=False
    )
    if proc.returncode:
        raise RuntimeError(proc.stderr.strip() or "ip command failed.")
    return proc.stdout


def can_interfaces() -> list[dict]:
    links = json.loads(run_ip("-details", "-json", "link", "show"))
    return [link for link in links if link.get("linkinfo", {}).get("info_kind") in ("can", "vcan")]


def register(server):
    @server.tool()
    def backend_status() -> dict:
        """Local runtime inventory. Does not open CAN, contact ROS or start ArmRobotUA."""
        return {
            "os": platform.platform(),
            "python": sys.executable,
            "control_backend": owner(),
            "packages": {
                p: installed(p) for p in ("mcp", "piper_sdk", "python-can", "python-can-agx-cando")
            },
            "commands": {p: shutil.which(p) for p in ("roslaunch", "ros2", "ip", "wsl")},
            "native_ros_modules": {p: util.find_spec(p) is not None for p in ("rospy", "rclpy")},
            "sdk_config": {
                "bus": os.getenv(
                    "ARMROBOT_SDK_BUS", "agx_cando" if sys.platform == "win32" else "socketcan"
                ),
                "channel": os.getenv("ARMROBOT_SDK_CHANNEL"),
                "protocol": os.getenv("ARMROBOT_SDK_PROTOCOL"),
                "writes_enabled": os.getenv("ARMROBOT_SDK_WRITES") == "1",
            },
            "ros_workspaces": {d: os.getenv(f"PIPER_ROS_{d.upper()}_SETUP") for d in ("noetic", "foxy")},
        }

    @server.tool()
    def piper_forward_kinematics(joints_deg: Six, dh_offset: Literal[0, 1] = 1) -> dict:
        """Offline SDK forward kinematics. Six joint angles in degrees. Returns each link's x,y,z (mm) and roll,pitch,yaw (degrees). Select offset to match the arm."""
        from piper_sdk import C_PiperForwardKinematics

        links = C_PiperForwardKinematics(dh_offset).CalFK([math.radians(v) for v in joints_deg])
        return {"units": ["mm", "mm", "mm", "deg", "deg", "deg"], "links": links, "flange": links[-1]}

    @server.tool()
    def piper_orientation(value: list[Scalar], source: Literal["rpy_deg", "quaternion_xyzw"]) -> dict:
        """Offline conversion between ROS xyzw quaternion and SDK XYZ roll/pitch/yaw in degrees."""
        from piper_sdk import euler_convert_quat, quat_convert_euler

        if source == "rpy_deg" and len(value) == 3:
            return {"xyzw": euler_convert_quat(*map(math.radians, value))}
        if source == "quaternion_xyzw" and len(value) == 4 and math.hypot(*value) > 1e-12:
            return {"rpy_deg": list(map(math.degrees, quat_convert_euler(*value)))}
        raise ValueError("Expected three Euler angles or a nonzero four-component quaternion.")

    @server.tool()
    def can_list_interfaces() -> list[dict]:
        """List actual Linux physical/virtual CAN interfaces, driver link information, bitrate and sysfs device path."""
        result = can_interfaces()
        for link in result:
            device = Path("/sys/class/net") / link["ifname"] / "device"
            link["device"] = str(device.resolve()) if device.exists() else None
        return result

    @server.tool()
    def can_activate(
        interface: Interface, bitrate: Annotated[int, Field(ge=10000, le=1000000)] = 1000000
    ) -> dict:
        """Configure and bring up one existing DOWN physical SocketCAN interface. Already-up matching links are idempotent. Identify the adapter first; process needs NET_ADMIN."""
        if owner() not in {"sdk", "ros"}:
            raise RuntimeError("Configure the sdk or ros control backend on the CAN host.")

        def get():
            for entry in can_interfaces():
                if entry["ifname"] == interface and entry["linkinfo"]["info_kind"] == "can":
                    return entry
            raise ValueError("No such physical CAN interface.")

        current = get()
        if "UP" in current["flags"]:
            if current["linkinfo"].get("info_data", {}).get("bittiming", {}).get("bitrate") != bitrate:
                raise RuntimeError(
                    "Interface active at different or unknown bitrate; bring it down locally when idle."
                )
            return current
        run_ip("link", "set", "dev", interface, "type", "can", "bitrate", str(bitrate))
        run_ip("link", "set", "dev", interface, "up")
        return get()

    @server.tool()
    def can_virtual_interface(interface: Interface, action: Literal["create", "delete"]) -> dict:
        """Create/activate or delete an explicitly named Linux vcan test interface. Never deletes a physical CAN interface."""
        require_owner("sdk")
        if not interface.startswith("vcan"):
            raise ValueError("Use a vcan-prefixed name for a virtual test device.")
        matches = [link for link in can_interfaces() if link["ifname"] == interface]
        if matches and matches[0]["linkinfo"]["info_kind"] != "vcan":
            raise ValueError("Named interface is physical.")
        if action == "create":
            if not matches:
                run_ip("link", "add", "dev", interface, "type", "vcan")
            run_ip("link", "set", "dev", interface, "up")
        elif matches:
            run_ip("link", "delete", "dev", interface, "type", "vcan")
        return {
            "interface": interface,
            "present": any(link["ifname"] == interface for link in can_interfaces()),
        }
