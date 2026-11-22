"""MCP tools for the pinned AgileX SDK, independent of ArmRobotUA."""
import atexit
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import sysconfig
import threading
from typing import Literal

REVISION = "b847e5393a7ce6ff8508d713eca7bdd3a42421b4"
CATALOG = json.loads(Path(__file__).with_name("sdk_api.json").read_text(encoding="utf8"))
CLASSES = {"v2": "C_PiperInterface_V2", "v3": "C_PiperInterface_V3", "legacy": "C_PiperInterface"}
PAGES = {"v2": "piper_interface_v2.py", "v3": "piper_interface_v3.py", "legacy": "piper_interface.py"}
Protocol = Literal["legacy", "v2", "v3"]


def catalog(protocol):
    if protocol not in CLASSES:
        raise ValueError("Choose legacy, v2 or v3.")
    base = CATALOG["v2"]
    if protocol == "legacy":
        return {name: {**base[name], "line": line} for name, line in CATALOG["legacy"].items()}
    return {**base, **CATALOG["v3"]} if protocol == "v3" else base


def describe(protocol, name):
    op = catalog(protocol).get(name)
    if op is None:
        raise ValueError(f"Unknown operation {name!r} for {protocol}. Use sdk_catalog.")
    version = "v2" if protocol == "v3" and name not in CATALOG["v3"] else protocol
    return {**op, "source": f"https://github.com/agilexrobotics/piper_sdk/blob/{REVISION}/piper_sdk/interface/{PAGES[version]}#L{op['line']}"}


def bounded(key, value, low, high):
    if not low <= value <= high:
        raise ValueError(f"{key} must be within [{low}, {high}]; received {value}")


def parameters(protocol, name, supplied):
    spec = describe(protocol, name)["parameters"]
    unexpected = supplied.keys() - spec.keys()
    if unexpected:
        raise ValueError(f"Unknown arguments: {sorted(unexpected)}")
    values = {}
    for key, field in spec.items():
        if key not in supplied and "default" not in field:
            raise ValueError(f"Missing argument {key}")
        value = supplied.get(key, field.get("default"))
        types = {"integer": (int,), "number": (int, float), "string": (str,)}[field["type"]]
        if type(value) not in types or (type(value) in (int, float) and not math.isfinite(value)):
            raise ValueError(f"Invalid {key}: expected {field['type']}")
        if "enum" in field and value not in field["enum"]:
            raise ValueError(f"{key} must be one of {field['enum']}")
        if field["type"] == "integer":
            bounded(key, value, -2147483648, 2147483647)
        values[key] = value
    bounds = {"move_spd_rate_ctrl": (0, 100), "residence_time": (0, 255), "gripper_effort": (0, 5000),
              "teaching_range_per": (100, 200), "teaching_friction": (1, 10),
              "end_max_linear_vel": (0, 65535), "end_max_angular_vel": (0, 65535),
              "end_max_linear_acc": (0, 65535), "end_max_angular_acc": (0, 65535),
              "max_angle_limit": (-32768, 32767), "min_angle_limit": (-32768, 32767)}
    for key, limits in bounds.items():
        if key in values:
            bounded(key, values[key], *limits)
    if "max_joint_acc" in values and values["max_joint_acc"] != 32767:
        bounded("max_joint_acc", values["max_joint_acc"], 0, 500)
    choices = {"linkage_config": (0, 250, 252), "feedback_offset": (0, 16, 32),
               "ctrl_offset": (0, 16, 32), "linkage_offset": (0, 16, 32), "max_range_config": (0, 70, 100)}
    for key, options in choices.items():
        if key in values and values[key] not in options:
            raise ValueError(f"{key} must be one of {options}")
    if name == "CrashProtectionConfig":
        for key, value in values.items():
            if value != 255:
                bounded(key, value, 0, 8)
    if name == "JointMitCtrl":
        torque = 16 if protocol == "v3" else 8
        for key, limits in {"motor_num": (1, 6), "pos_ref": (-12.5, 12.5), "vel_ref": (-45, 45),
                            "kp": (0, 500), "kd": (-5, 5), "t_ref": (-torque, torque)}.items():
            bounded(key, values[key], *limits)
    if name == "MotorAngleLimitMaxSpdSet":
        low, high = values["min_angle_limit"], values["max_angle_limit"]
        if 32767 not in (low, high) and low > high:
            raise ValueError("Motor minimum exceeds maximum.")
    if "max_joint_spd" in values and values["max_joint_spd"] != 32767:
        bounded("max_joint_spd", values["max_joint_spd"], 0, 3000)
    if "min_val" in values and values["min_val"] > values["max_val"]:
        raise ValueError("Minimum exceeds maximum.")
    return values


def settings():
    protocol = os.environ.get("ARMROBOT_SDK_PROTOCOL")
    channel = os.environ.get("ARMROBOT_SDK_CHANNEL")
    bus = os.environ.get("ARMROBOT_SDK_BUS", "agx_cando" if sys.platform == "win32" else "socketcan")
    if protocol not in CLASSES or not channel:
        raise RuntimeError("Set ARMROBOT_SDK_PROTOCOL and ARMROBOT_SDK_CHANNEL on the CAN host.")
    if bus not in {"agx_cando", "socketcan", "slcan", "gs_usb", "pcan", "virtual"}:
        raise ValueError(f"Unsupported python-can interface {bus!r}.")
    if bus == "agx_cando":
        if sys.platform != "win32":
            raise ValueError("The manufacturer's agx_cando USB-CAN backend runs on Windows.")
        if sysconfig.get_platform() not in {"win32", "win-amd64"}:
            raise ValueError("agx_cando supplies x86/x64 DLLs. Use a matching Windows Python process.")
        if not channel.isascii() or not channel.isdecimal() or not 0 <= int(channel) < 255:
            raise ValueError("agx_cando requires a decimal adapter index 0..254, e.g. ARMROBOT_SDK_CHANNEL=0.")
        channel = str(int(channel))
    return protocol, channel, bus


class Session:
    def __init__(self, worker_script=None):
        self.worker_script = Path(worker_script or Path(__file__).with_name("sdk_worker.py")).resolve()
        self.pipe = None
        self.process = None
        self.replies = None
        self.reader = None
        self.generation = 0
        self.lock = threading.RLock()

    def close(self):
        cancel = getattr(self, "cancel_path_run", None)
        if cancel:
            cancel("SDK connection closed")
        with self.lock:
            if self.pipe is not None:
                try:
                    self.pipe.write("null\n")
                    self.pipe.flush()
                except (OSError, EOFError):
                    pass
                try:
                    self.pipe.close()
                except OSError:
                    pass
            if self.process is not None:
                try:
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=3)
                self.reader.join(timeout=1)
                self.process.stdout.close()
            self.pipe = self.process = self.reader = self.replies = None

    def receive(self, opening=False):
        try:
            item = self.replies.get(timeout=8)
        except queue.Empty:
            self.close()
            if opening:
                raise TimeoutError("SDK worker startup timed out. No arm command was requested.")
            raise TimeoutError("SDK timed out. Session closed; result unknown. Inspect the device before another command.")
        if isinstance(item, Exception):
            code = self.process.poll()
            self.close()
            raise RuntimeError(f"SDK worker disconnected (exit={code}); inspect device state before retry. {item}") from item
        ok, data = item
        if not ok:
            raise RuntimeError(data)
        return data

    def open(self):
        with self.lock:
            if self.pipe is not None:
                raise RuntimeError("SDK session already open.")
            settings()
            # Explicit private stdio works from an MCP client with redirected standard handles on Windows.
            executable = sys.executable
            env = os.environ.copy()
            if sys.platform == "win32" and sys.prefix != sys.base_prefix:
                # Avoid a venv redirector intermediary: timeouts must stop the process holding the CAN adapter.
                executable = sys._base_executable
                env["__PYVENV_LAUNCHER__"] = sys.executable
            proc = subprocess.Popen([executable, "-B", "-u", "-X", "utf8", str(self.worker_script), "--sdk-worker"],
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding="utf8",
                                    env=env, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            replies = queue.Queue()

            def read_replies():
                try:
                    for line in proc.stdout:
                        reply = json.loads(line)
                        if not isinstance(reply, list) or len(reply) != 2 or type(reply[0]) is not bool:
                            raise ValueError("Invalid SDK worker reply.")
                        replies.put(reply)
                    replies.put(EOFError("Private reply pipe closed."))
                except Exception as exc:
                    replies.put(exc)

            self.pipe, self.process, self.replies = proc.stdin, proc, replies
            self.reader = threading.Thread(target=read_replies, daemon=True, name="piper-sdk-worker-output")
            self.reader.start()
            try:
                info = self.receive(opening=True)
                self.generation += 1
                return info
            except BaseException:
                self.close()
                raise

    def call(self, name, args):
        interrupt = name in {"EmergencyStop", "ResetPiper", "DisableArm", "DisablePiper"}
        if name == "MotionCtrl_1":
            interrupt = (args.get("emergency_stop") == 1 or args.get("track_ctrl") in (1, 3, 4, 6)
                         or args.get("grag_teach_ctrl") in (2, 4, 6))
        if name == "EnableArm" and args.get("enable_flag") == 1:
            interrupt = True
        if interrupt:
            cancel = getattr(self, "cancel_path_run", None)
            if cancel:
                cancel(f"SDK {name} requested")
        with self.lock:
            if self.pipe is None:
                raise RuntimeError("Call sdk_open on the configured CAN host first.")
            try:
                self.pipe.write(json.dumps([name, args], allow_nan=False) + "\n")
                self.pipe.flush()
            except (OSError, EOFError) as exc:
                self.close()
                raise RuntimeError("SDK worker closed; inspect state before retry.") from exc
            return self.receive()


def register(server):
    session = Session()
    atexit.register(session.close)

    @server.tool()
    def sdk_catalog(protocol: Protocol | None = None, operation: str = "") -> dict:
        """List SDK operations by kind, or inspect one method's named arguments, defaults and vendor source."""
        protocol = protocol or os.environ.get("ARMROBOT_SDK_PROTOCOL", "v2")
        if operation:
            return describe(protocol, operation)
        ops = catalog(protocol)
        return {"revision": REVISION, "protocol": protocol,
                "operations": {kind: [n for n, s in ops.items() if s["kind"] == kind]
                               for kind in ("read", "query", "local", "command")}}

    @server.tool()
    def sdk_open() -> dict:
        """Open the configured CAN interface for passive feedback reception. No motion, enable or automatic queries."""
        return session.open()

    @server.tool()
    def sdk_close() -> dict:
        """Release the SDK connection. This closes the transport; use the physical stop for emergencies."""
        session.close()
        return {"closed": True}

    @server.tool()
    def sdk_read(operation: str, arguments: dict | None = None) -> dict:
        """Read a cached SDK value. A zero time_stamp means no feedback received."""
        protocol, _, _ = settings()
        if describe(protocol, operation)["kind"] != "read":
            raise ValueError("Select a read method from sdk_catalog.")
        return session.call(operation, parameters(protocol, operation, arguments or {}))

    @server.tool()
    def sdk_call(operation: str, arguments: dict | None = None, execute: bool = False,
                 protocol: Protocol | None = None) -> dict:
        """Validate a native SDK operation in vendor units; execute=true dispatches once. Use physical actions only for the operator's specific request with clear workspace. Disable/reset may release brakes, configuration can alter zero and limits. Read device feedback to verify results."""
        protocol = protocol or os.environ.get("ARMROBOT_SDK_PROTOCOL", "v2")
        op = describe(protocol, operation)
        args = parameters(protocol, operation, arguments or {})
        if not execute:
            return {"preview": True, "protocol": protocol, "operation": operation,
                    "arguments": args, "kind": op["kind"], "source": op["source"],
                    "device_preconditions_checked": False}
        actual_protocol, _, _ = settings()
        if protocol != actual_protocol:
            raise ValueError("Requested protocol differs from configured protocol.")
        return session.call(operation, args)

    import sdk_targets
    import sdk_motion
    sdk_targets.register(server, session)
    sdk_motion.register(server, session)
    return session
