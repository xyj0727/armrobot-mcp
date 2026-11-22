"""One-shot PiPER Cartesian and gripper operations in engineering units."""

import json
import math
import os
import time
from typing import Annotated, Literal

from pydantic import Field
from sdk_backend import Protocol, bounded, parameters, settings

AXES = ("X", "Y", "Z", "RX", "RY", "RZ")
Pose = Annotated[list[float], Field(min_length=6, max_length=6)]
Speed = Annotated[int, Field(ge=1, le=100, strict=True)]


def scaled(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 2147483.648:
        raise ValueError(f"{label} must be finite and representable in the SDK signed 32-bit field")
    raw = round(value * 1000)
    bounded(label, raw, -(2**31), 2**31 - 1)
    return raw


def pose_args(pose):
    if len(pose) != 6:
        raise ValueError("Provide X, Y, Z in mm and RX, RY, RZ in degrees")
    coords = {axis: scaled(value, axis) for axis, value in zip(AXES, pose)}
    configured = os.environ.get("ARMROBOT_SDK_CARTESIAN_LIMITS")
    if configured is not None:
        limits = json.loads(configured)
        if not isinstance(limits, dict) or limits.keys() != coords.keys():
            raise ValueError("Site Cartesian limits must specify exactly X, Y, Z, RX, RY, RZ")
        for axis, pair in limits.items():
            if (
                not isinstance(pair, list)
                or len(pair) != 2
                or not all(type(v) in (int, float) and math.isfinite(v) for v in pair)
                or pair[0] > pair[1]
            ):
                raise ValueError(f"Invalid native axis limits for {axis}")
            bounded(axis, coords[axis], *pair)
    return coords


def mode_step(mode, speed):
    if type(speed) is not int or not 1 <= speed <= 100:
        raise ValueError("Speed must be an integer percentage from 1 to 100")
    return "MotionCtrl_2", {
        "ctrl_mode": 1,
        "move_mode": mode,
        "move_spd_rate_ctrl": speed,
        "is_mit_mode": 0,
    }


def check_arc(start, via, end):
    # Check the quantized positions the firmware will actually receive.
    a = [via[k] - start[k] for k in AXES[:3]]
    b = [end[k] - start[k] for k in AXES[:3]]
    if all(a[i] * b[j] == a[j] * b[i] for i, j in ((0, 1), (0, 2), (1, 2))):
        raise ValueError("MoveC needs three distinct non-collinear Cartesian positions")


def value_of(value):
    # Enum feedback is serialized by sdk_worker with a value and a name.
    return value["value"] if isinstance(value, dict) else value


def arm_feedback(session):
    feedback = session.call("GetArmStatus", {})
    age = feedback.get("age_seconds")
    if age is None or not 0 <= age <= 1:
        raise RuntimeError("No fresh arm status feedback")
    packet = feedback["result"]
    status = packet["arm_status"]
    if value_of(status["arm_status"]) != 0 or status["err_code"] != 0:
        raise RuntimeError("The controller reported an arm error")
    return packet["time_stamp"], status


def verify_mode(session, mode, after=None):
    deadline = time.monotonic() + 1.5
    while True:
        stamp, status = arm_feedback(session)
        if (
            value_of(status["ctrl_mode"]) == 1
            and value_of(status["mode_feed"]) == mode
            and (after is None or stamp > after)
        ):
            return
        if after is None or time.monotonic() >= deadline:
            raise RuntimeError("Requested CAN motion mode has no matching fresh controller feedback")
        time.sleep(0.01)


def preflight(session, mode, first):
    _, status = arm_feedback(session)
    if value_of(status["ctrl_mode"]) not in ((1,) if mode is None else (0, 1)):
        raise RuntimeError("The controller is not available for the requested CAN operation")
    if mode is None:
        limits = session.call("GetSDKGripperRangeParam", {})["result"]
        if not isinstance(limits, list) or len(limits) != 2 or not all(math.isfinite(v) for v in limits):
            raise ValueError("Invalid SDK gripper range feedback")
        bounded(
            "gripper width (native units)", first["gripper_angle"], *(round(v * 1000000) for v in limits)
        )
        return
    if value_of(status["motion_status"]) != 0:
        raise RuntimeError("The arm has not reached its previous target")
    report = session.call("GetArmLowSpdInfoMsgs", {})
    ages = report["individual_drive_age_seconds"]
    for index in range(1, 7):
        age = ages.get(f"J{index}")
        if (
            age is None
            or not 0 <= age <= 1
            or value_of(report["result"][f"motor_{index}"]["foc_status_code"]) != 0x40
        ):
            raise RuntimeError(f"J{index} lacks fresh healthy enabled-drive feedback")


def run_plan(session, requested_protocol, execute, steps, mode=None):
    protocol = requested_protocol or os.environ.get("ARMROBOT_SDK_PROTOCOL", "v2")
    # Validate even the last point/marker and native method signature before opening the dispatch loop.
    plan = [{"operation": name, "arguments": parameters(protocol, name, args)} for name, args in steps]
    report = {"protocol": protocol, "steps": plan, "device_outcome_verified": False}
    if mode is not None:
        report.update(
            site_axis_limits_checked="ARMROBOT_SDK_CARTESIAN_LIMITS" in os.environ,
            swept_path_collision_checked=False,
        )
    if not execute:
        return dict(report, preview=True, device_preconditions_checked=False)
    if protocol != settings()[0]:
        raise ValueError("Requested and configured protocol differ")
    with session.lock:
        preflight(session, mode, plan[0]["arguments"])
        completed = []
        for index, step in enumerate(plan):
            phase = "feedback_before_write"
            try:
                # An arc consists of independent stored points. Do not commit in a changed mode.
                if mode is not None and index > 0:
                    # Demand a fresh sample after the mode frame, even when the device already selected the same mode.
                    after = arm_feedback(session)[0] if index == 1 else None
                    verify_mode(session, mode, after=after)
                phase = "transmitting"
                receipt = session.call(step["operation"], step["arguments"])
                completed.append({"operation": step["operation"], "frames_sent": receipt["frames_sent"]})
                if step["operation"] == "MoveCAxisUpdateCtrl":
                    time.sleep(0.001)
            except Exception as exc:  # noqa: BLE001 - a partially transmitted sequence always needs a receipt.
                return dict(
                    report,
                    ok=False,
                    completed=completed,
                    failed_step=index + 1,
                    phase=phase,
                    failed_step_delivery="unknown" if phase == "transmitting" else "not_sent",
                    error=str(exc),
                    recovery="Read feedback and inspect the current pose before a new request. Do not replay this sequence.",
                )
    return dict(
        report, ok=True, completed=completed, frames_sent=sum(s["frames_sent"] for s in completed)
    )


def register(server, session):
    @server.tool()
    def sdk_move_pose(
        pose_mm_deg: Pose,
        mode: Literal["point", "linear"],
        speed_percent: Speed,
        execute: bool = False,
        protocol: Protocol | None = None,
    ) -> dict:
        """MoveP or MoveL to a six-value absolute end pose (XYZ mm, RX/RY/RZ degrees). Preview by default. Motion preserves the gripper command."""
        code = {"point": 0, "linear": 2}[mode]
        return run_plan(
            session,
            protocol,
            execute,
            [mode_step(code, speed_percent), ("EndPoseCtrl", pose_args(pose_mm_deg))],
            code,
        )

    @server.tool()
    def sdk_move_arc(
        start_mm_deg: Pose,
        via_mm_deg: Pose,
        end_mm_deg: Pose,
        speed_percent: Speed,
        execute: bool = False,
        protocol: Protocol | None = None,
    ) -> dict:
        """Vendor MoveC three-pose sequence. Each pose is XYZ mm and RX/RY/RZ degrees in the base frame. Preview contains the mode and the ordered start/via/end markers."""
        start, via, end = (pose_args(point) for point in (start_mm_deg, via_mm_deg, end_mm_deg))
        check_arc(start, via, end)
        mode = mode_step(3, speed_percent)
        steps = [mode]
        for marker, pose in enumerate((start, via, end), 1):
            steps.extend([("EndPoseCtrl", pose), ("MoveCAxisUpdateCtrl", {"instruction_num": marker})])
        steps.append(mode)
        return run_plan(session, protocol, execute, steps, 3)

    @server.tool()
    def sdk_gripper(
        width_mm: float, torque_nm: float, execute: bool = False, protocol: Protocol | None = None
    ) -> dict:
        """Command the gripper in width mode (millimetres, torque 0–5 N·m). The single GripperCtrl enables the gripper and keeps its current zero calibration. Device SDK range is checked on execute."""
        if not math.isfinite(width_mm) or width_mm < 0:
            raise ValueError("Gripper width must be finite and nonnegative")
        if not math.isfinite(torque_nm) or not 0 <= torque_nm <= 5:
            raise ValueError("Gripper torque must be within 0–5 N·m")
        cmd = {
            "gripper_angle": scaled(width_mm, "width_mm"),
            "gripper_effort": scaled(torque_nm, "torque_nm"),
            "gripper_code": 1,
            "set_zero": 0,
        }
        return run_plan(session, protocol, execute, [("GripperCtrl", cmd)])
