"""Dedicated CAN connection. Only the catalog's typed device operations cross the pipe."""
from contextlib import contextmanager, ExitStack
from enum import Enum
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
import threading
import time

from control_owner import require_owner
from sdk_backend import CLASSES, bounded, describe, parameters, settings


def serial(value):
    if isinstance(value, Enum):
        return {"value": value.value, "name": value.name}
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (tuple, list, bytes, bytearray)):
        return [serial(item) for item in value]
    if isinstance(value, dict):
        return {str(key): serial(item) for key, item in value.items()}
    names = {key for key in vars(value) if not key.startswith("_")}
    for cls in type(value).__mro__:
        names.update(key for key, member in vars(cls).items()
                     if not key.startswith("_") and isinstance(member, property))
    return {key: serial(getattr(value, key)) for key in sorted(names)}


@contextmanager
def channel_lease(bus, channel):
    key = hashlib.sha256(f"{bus}:{channel}".encode()).hexdigest()[:24]
    path = Path(tempfile.gettempdir()) / f"armrobot-can-{key}.lock"
    with path.open("a+b") as file:
        try:
            if sys.platform == "win32":
                import msvcrt
                file.seek(0)
                msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError("Another SDK worker already has this CAN channel open.") from exc
        yield


class Feedback:
    """Track individual frames because the SDK exposes one timestamp for all six drives."""
    def __init__(self, arm):
        port = arm.GetCanBus()
        self.lock = threading.RLock()
        self.status_received = None
        self.drives = {}
        self.joints = {}
        self.pose_groups = {}
        self.limits = {}
        self.accelerations = {}
        parse = port.callback_function

        def observe(frame):
            with self.lock:
                if frame.is_extended_id or frame.is_error_frame or frame.is_remote_frame:
                    return
                identifier = frame.arbitration_id
                if (0x261 <= identifier <= 0x266 or 0x2A2 <= identifier <= 0x2A7
                        or identifier in (0x2A1, 0x473, 0x47C)) and len(frame.data) != 8:
                    return
                parse(frame)
                # USB devices may timestamp from their boot; kernel epoch stamps also reveal queued stale data.
                arrival = time.monotonic()
                if frame.timestamp >= 1000000000:
                    arrival -= max(0.0, time.time() - frame.timestamp)
                if identifier == 0x2A1:
                    self.status_received = arrival
                if 0x2A2 <= identifier <= 0x2A4:
                    axes = (("X", "Y"), ("Z", "RX"), ("RY", "RZ"))[identifier - 0x2A2]
                    msg = arm.GetArmEndPoseMsgs()
                    pair = [int.from_bytes(frame.data[i:i+4], "big", signed=True) for i in (0, 4)]
                    if msg.time_stamp == frame.timestamp and pair == [getattr(msg.end_pose, k+"_axis") for k in axes]:
                        self.pose_groups[identifier] = arrival
                    else:
                        self.pose_groups.pop(identifier, None)
                if 0x2A5 <= identifier <= 0x2A7:
                    first = 2 * (identifier - 0x2A5) + 1
                    for offset in (0, 1):
                        value = int.from_bytes(frame.data[offset * 4:offset * 4 + 4], "big", signed=True)
                        self.joints[f"J{first + offset}"] = (value, arrival)
                if 0x261 <= identifier <= 0x266:
                    self.drives[identifier - 0x260] = arrival
                # V2/V3 reuse rx_msg. Save each solicited reply before the next frame mutates the same SDK object.
                if identifier == 0x473 and 1 <= frame.data[0] <= 6:
                    msg = arm.GetCurrentMotorAngleLimitMaxVel().current_motor_angle_limit_max_vel
                    self.limits[frame.data[0]] = (frame.timestamp, serial(msg))
                if identifier == 0x47C and 1 <= frame.data[0] <= 6:
                    msg = arm.GetCurrentMotorMaxAccLimit().current_motor_max_acc_limit
                    self.accelerations[frame.data[0]] = (frame.timestamp, serial(msg))

        port.callback_function = observe

    def drive_ages(self):
        now = time.monotonic()
        return {f"J{i}": now - self.drives[i] if i in self.drives else None for i in range(1, 7)}

    def aggregate(self, name):
        if name == "GetAllMotorAngleLimitMaxSpd":
            replies, key = self.limits, "all_motor_angle_limit_max_spd"
        else:
            replies, key = self.accelerations, "all_motor_max_acc_limit"
        items = [replies.get(i) for i in range(7)]
        return {"time_stamp": max((v[0] for v in items if v), default=0),
                key: {"motor": [v[1] if v else None for v in items]},
                "individual_time_stamps": [v[0] if v else None for v in items]}


def joint_target(arm, feedback, index, degrees):
    lo, hi = arm.GetSDKJointLimitParam(joint_name=f"j{index}")
    bounded(f"J{index} SDK limit (degrees)", degrees, math.degrees(lo), math.degrees(hi))
    reply = feedback.limits.get(index)
    motor = reply[1] if reply else {}
    if motor.get("motor_num") != index or motor["min_angle_limit"] >= motor["max_angle_limit"]:
        raise RuntimeError(f"Missing J{index} hardware limits. Query SearchAllMotorMaxAngleSpd and check the response.")
    bounded(f"J{index} hardware limit (degrees)", degrees, motor["min_angle_limit"] / 10, motor["max_angle_limit"] / 10)


def guard_command(arm, protocol, name, args, feedback):
    if name.startswith("SetSDK"):
        return
    if name in {"EmergencyStop", "MotionCtrl_1"} and args["emergency_stop"] == 1 and not (
        args.get("track_ctrl") or args.get("grag_teach_ctrl")
    ):
        return
    snapshot = arm.GetArmStatus()
    if feedback.status_received is None or not 0 <= time.monotonic() - feedback.status_received <= 1:
        raise RuntimeError("No recent controller status feedback (1 s). Check adapter, protocol and controller.")
    status = snapshot.arm_status
    speed = args.get("max_joint_spd", 0)
    if 300 < speed < 32767:
        version = re.fullmatch(r"S-V(\d+)\.(\d+)[.\-](\d+)", str(arm.GetPiperFirmwareVersion()))
        if not version or tuple(map(int, version.groups())) >= (1, 5, 8):
            raise ValueError("Raw speeds above 300 need confirmed firmware earlier than V1.5-8. Query the firmware or use documented newer scaling.")
    if name in {"ModeCtrl", "MotionCtrl_2"} and args["ctrl_mode"] == 1 and int(status.ctrl_mode) not in (0, 1):
        raise RuntimeError("Another control mode owns the device. Release it before switching to CAN.")
    modes = {"JointCtrl": {1}, "EndPoseCtrl": {0, 2, 3}, "MoveCAxisUpdateCtrl": {3},
             "JointMitCtrl": {6 if protocol == "v3" else 4}}
    if name in modes:
        if int(status.ctrl_mode) != 1 or int(status.arm_status) != 0 or status.err_code:
            raise RuntimeError("Joint/pose motion requires normal CAN control feedback without arm errors.")
        if int(status.mode_feed) not in modes[name]:
            raise RuntimeError(f"Wrong feedback motion mode for {name}. Required modes: {sorted(modes[name])}.")
        ages = feedback.drive_ages()
        if any(t is None or not 0 <= t <= 1 for t in ages.values()):
            raise RuntimeError(f"Missing or stale individual drive feedback (s): {ages}")
        drivers = arm.GetArmLowSpdInfoMsgs()
        if any(getattr(drivers, f"motor_{i}").foc_status_code != 0x40 for i in range(1, 7)):
            raise RuntimeError("One or more drives report inactive enable, fault, collision or stall.")
        enabled = arm.GetArmEnableStatus()
        if len(enabled) != 6 or not all(enabled):
            raise RuntimeError("All six drives must report enabled.")
    if name == "JointCtrl":
        for index in range(1, 7):
            joint_target(arm, feedback, index, args[f"joint_{index}"] / 1000)
    elif name == "JointMitCtrl":
        joint_target(arm, feedback, args["motor_num"], math.degrees(args["pos_ref"]))
    elif name == "EndPoseCtrl" and "ARMROBOT_SDK_CARTESIAN_LIMITS" in os.environ:
        limits = json.loads(os.environ["ARMROBOT_SDK_CARTESIAN_LIMITS"])
        if not isinstance(limits, dict) or set(limits) != set(args):
            raise ValueError("ARMROBOT_SDK_CARTESIAN_LIMITS requires exactly X, Y, Z, RX, RY, RZ.")
        for key, value in args.items():
            pair = limits.get(key) if isinstance(limits, dict) else None
            if (not isinstance(pair, list) or len(pair) != 2 or
                    not all(type(x) in (int, float) and math.isfinite(x) for x in pair) or pair[0] > pair[1]):
                raise ValueError(f"Configure ARMROBOT_SDK_CARTESIAN_LIMITS for {key} in native SDK units.")
            bounded(key, value, *pair)
    elif name in {"GripperCtrl", "GripperCtrl_V3"}:
        angle = args["gripper_code"] >= 4
        lo, hi = arm.GetSDKGripperAngleLimitParam() if angle else arm.GetSDKGripperRangeParam()
        key = "gripper_val" if name == "GripperCtrl_V3" else "gripper_angle"
        factor = 1000 if angle else 1000000
        bounded(key, args[key], round(lo * factor), round(hi * factor))


def call(arm, protocol, bus, feedback, name, supplied):
    kind = describe(protocol, name)["kind"]
    args = parameters(protocol, name, supplied)
    if kind != "read" and bus != "virtual":
        require_owner("sdk")
    if name == "SetInstructionResponse":
        raise ValueError("Upstream deprecated SetInstructionResponse and sends no command.")
    if name == "ArmParamEnquiryAndConfig" and args["param_enquiry"] and not (
        args["param_setting"] or args["data_feedback_0x48x"] or args["end_load_param_setting_effective"]
    ):
        kind = "query"
    if kind == "command":
        if os.environ.get("ARMROBOT_SDK_WRITES") != "1":
            raise RuntimeError("Device writes are off. Configure ARMROBOT_SDK_WRITES=1 on the CAN host.")
        with feedback.lock:
            guard_command(arm, protocol, name, args, feedback)
    if kind in {"read", "local"} or name.startswith("SetSDK"):
        with feedback.lock:
            if name in {"GetAllMotorAngleLimitMaxSpd", "GetAllMotorMaxAccLimit"}:
                data = feedback.aggregate(name)
            else:
                data = serial(getattr(arm, name)(**args))
            result = {"operation": name, "result": data, "frames_sent": 0}
            if name == "GetArmStatus":
                received = feedback.status_received
                result["age_seconds"] = time.monotonic() - received if received is not None else None
                result["status_monotonic"] = received
            if name in {"GetArmEnableStatus", "GetArmLowSpdInfoMsgs", "GetDriverStates"}:
                result["individual_drive_age_seconds"] = feedback.drive_ages()
            if name == "GetArmJointMsgs":
                now = time.monotonic()
                result["measured_mdeg"] = {k: val for k, (val, _) in feedback.joints.items()}
                result["individual_angle_age_seconds"] = {f"J{i}": now - feedback.joints[f"J{i}"][1]
                    if f"J{i}" in feedback.joints else None for i in range(1, 7)}
                result["axis_group_monotonic"] = [feedback.joints[f"J{i}"][1] if f"J{i}" in feedback.joints
                                                   else None for i in (1, 3, 5)]
            if name == "GetArmEndPoseMsgs":
                result["axis_group_monotonic"] = [feedback.pose_groups.get(i) for i in (0x2A2, 0x2A3, 0x2A4)]
            return result
    # The SDK logs individual send failures instead of raising. Surface partial dispatch without retrying.
    port = arm.GetCanBus()
    original = port.SendCanMessage
    sent = 0

    def checked(*values, **kw):
        nonlocal sent
        code = original(*values, **kw)
        if code != port.CAN_STATUS.SEND_MESSAGE_SUCCESS:
            raise RuntimeError(f"CAN transmit failed ({code}); {sent} earlier frame(s) submitted. Inspect feedback before retry.")
        sent += 1
        return code

    port.SendCanMessage = checked
    try:
        with feedback.lock:
            if name in {"MotorAngleLimitMaxSpdSet", "MotorMaxSpdSet"}:
                feedback.limits.pop(args["motor_num"], None)
            if name == "JointMaxAccConfig":
                feedback.accelerations.pop(args["motor_num"], None)
            if name == "JointConfig" and args["acc_param_is_effective"]:
                if args["joint_num"] == 7:
                    feedback.accelerations.clear()
                else:
                    feedback.accelerations.pop(args["joint_num"], None)
            if name == "ArmParamEnquiryAndConfig" and args["param_setting"] == 2:
                feedback.limits.clear()
                feedback.accelerations.clear()
        result = getattr(arm, name)(**args)
    except Exception as exc:
        if sent:
            raise RuntimeError(f"{name} interrupted after {sent} CAN frame(s). Inspect device feedback before retry. {exc}") from exc
        raise
    finally:
        port.SendCanMessage = original
    if not sent:
        raise RuntimeError(f"{name} returned without submitting a CAN frame. Verify SDK and feedback before retry.")
    response = {"operation": name, "result": serial(result), "frames_sent": sent, "device_outcome_verified": False}
    if name == "EndPoseCtrl":
        response.update(site_axis_limits_checked="ARMROBOT_SDK_CARTESIAN_LIMITS" in os.environ,
                        swept_path_collision_checked=False)
    return response


def run(pipe):
    try:
        protocol, channel, bus = settings()
        if bus != "virtual":
            require_owner("sdk")
        import piper_sdk
        sdk_version = importlib.metadata.version("piper-sdk")
        if sdk_version != "0.7.0a1":
            raise RuntimeError(f"Expected piper-sdk 0.7.0a1; found {sdk_version}. Install the SDK.md revision.")
        with ExitStack() as cleanup:
            cleanup.enter_context(channel_lease(bus, channel))
            cls = getattr(piper_sdk, CLASSES[protocol])
            arm = cls(channel, can_auto_init=False, start_sdk_joint_limit=True, start_sdk_gripper_limit=True)
            adapter_channel = int(channel) if bus in {"gs_usb", "agx_cando"} else channel
            if bus == "gs_usb" and adapter_channel < 0:
                raise ValueError("gs_usb expects a nonnegative adapter index.")
            if bus == "agx_cando":
                # PiPER SDK supplies local_loopback=False and receive_own_messages=False to python-can.
                # Distinguish a missing plugin from a missing/occupied USB adapter before native initialization.
                import can
                if "agx_cando" not in can.interfaces.BACKENDS:
                    raise RuntimeError("agx_cando entry point missing. Install the Windows package from requirements-sdk.txt.")
            arm.CreateCanBus(adapter_channel, bustype=bus, expected_bitrate=1000000, judge_flag=bus == "socketcan")
            port = arm.GetCanBus()
            cleanup.callback(port.Close)
            if port.recv_bus is None or port.send_bus is None:
                raise ConnectionError("CAN adapter did not open. Check device access and driver.")
            feedback = Feedback(arm)
            arm.ConnectPort(piper_init=False)
            cleanup.callback(arm.DisconnectPort)
            if not arm.get_connect_status():
                raise ConnectionError("SDK connection did not open.")
            pipe.send((True, {"transport_open": True, "protocol": protocol, "bus": bus, "channel": channel,
                              "sdk_version": sdk_version, "hardware_feedback_verified": False}))
            while (request := pipe.recv()) is not None:
                try:
                    name, args = request
                    from sdk_targets import WORKER_ACTIONS
                    action = WORKER_ACTIONS.get(name)
                    if action is None:
                        data = call(arm, protocol, bus, feedback, name, args)
                    else:
                        data = action(arm, protocol, bus, feedback, **args)
                    pipe.send((True, data))
                except Exception as exc:
                    pipe.send((False, f"{type(exc).__name__}: {exc}"))
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        pipe.send((False, f"{type(exc).__name__}: {exc}"))
    finally:
        pipe.close()


class WorkerPipe:
    def __init__(self):
        # Keep a private copy for protocol replies before redirecting vendor diagnostics to stderr.
        self.output = os.fdopen(os.dup(sys.stdout.fileno()), "w", encoding="utf8", newline="\n")
        if sys.stderr is None:
            with open(os.devnull, "w") as sink:
                os.dup2(sink.fileno(), sys.stdout.fileno())
        else:
            os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    def send(self, message):
        self.output.write(json.dumps(message, allow_nan=False) + "\n")
        self.output.flush()

    def recv(self):
        line = sys.stdin.readline()
        return json.loads(line) if line else None

    def close(self):
        self.output.close()


if __name__ == "__main__":
    run(WorkerPipe())
