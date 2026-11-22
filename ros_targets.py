"""Single-use joint targets for the two pinned PiPER ROS drivers."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Annotated, Literal
from uuid import uuid4

from pydantic import Field

import ros_backend as ros
from control_owner import require_owner
from ros_worker import check_motion_status

Axis = Literal["J1", "J2", "J3", "J4", "J5", "J6"]
Number = Annotated[float, Field(allow_inf_nan=False)]
AXES = tuple(f"J{i}" for i in range(1, 7))
PLAN_SECONDS = 120
SAMPLE_MAX_AGE_SECONDS = 5
TOLERANCE_DEG = 0.1
# Both pinned drivers use this approximate factor when publishing physical joint readings.
FEEDBACK_RAD_PER_DEG = 0.017444
FOXY_COMMAND_MILLIDEG_PER_RAD = 57324.840764


@dataclass
class Plan:
    distro: str
    start: dict
    target: dict
    stamp_ns: int
    speed: int
    gripper: float | None
    effort: float
    route: tuple
    expires: float
    state: str = "planned"


_plans: dict[str, Plan] = {}
_lock = threading.Lock()
_sending = threading.Lock()


def _route(distro):
    return (ros._name(distro, "arm_status"), ros._name(distro, "joint_states_single"),
            ros._joint_topic(distro), ros._cfg(distro, "SETUP"), ros._cfg(distro, "WSL_DISTRO"))


def _sample(distro, route):
    status = ros._call(distro, "read", name=route[0], type=ros.FEEDBACK["arm_status"])["message"]
    msg = ros._call(distro, "read", name=route[1], type=ros.FEEDBACK["joint_states_single"])["message"]
    names, positions = msg["name"], msg["position"]
    if len(names) != len(positions) or len(names) != len(set(names)):
        raise ValueError("Joint feedback has duplicate names or inconsistent array lengths")
    origin = 1 if distro == "noetic" else 0
    by_name = dict(zip(names, positions))
    expected = [f"joint{i}" for i in range(origin, origin + 6)]
    if any(name not in by_name for name in expected):
        raise ValueError("Missing named PiPER joint feedback for " + distro)
    angles = {axis: round(by_name[name] / FEEDBACK_RAD_PER_DEG, 6)
              for axis, name in zip(AXES, expected)}
    ros._finite(angles.values())
    stamp = msg.get("header", {}).get("stamp", {})
    sec_key, ns_key = ("secs", "nsecs") if distro == "noetic" else ("sec", "nanosec")
    seconds, nanos = stamp.get(sec_key), stamp.get(ns_key)
    if type(seconds) is not int or type(nanos) is not int or not (seconds > 0 and 0 <= nanos < 10**9):
        raise ValueError("Expected the pinned driver's nonzero ROS joint timestamp")
    stamp_ns = seconds * 10**9 + nanos
    age = (time.time_ns() - stamp_ns) / 10**9
    if age < -1 or age > SAMPLE_MAX_AGE_SECONDS:
        raise RuntimeError("Joint telemetry is stale or clocks differ; synchronize the ROS and MCP hosts")
    return angles, status, stamp_ns


def _healthy(status):
    try:
        check_motion_status(SimpleNamespace(**status))
    except AttributeError as exc:
        raise ValueError("Incomplete arm_status message") from exc


def _clean(now):
    for key, plan in list(_plans.items()):
        if now > plan.expires + (0 if plan.state == "planned" else 3600):
            del _plans[key]


def ros_plan_joint_target(distro: ros.Distro, values_deg: dict[Axis, Number], speed_percent: ros.Percent,
                          relative: bool = False, gripper_input_m: ros.Width | None = None,
                          gripper_effort: ros.Effort = 1) -> dict:
    """Preview a ROS joint target in degrees. Unspecified joints retain measured angles. Noetic can omit the gripper. Foxy requires an explicit driver input (metres; doubled in RViz mode). ROS and MCP host clocks must be synchronized."""
    if distro not in ("noetic", "foxy") or not values_deg or not set(values_deg).issubset(AXES):
        raise ValueError("Supply a supported ROS distro and one or more axes from J1 to J6")
    if not 1 <= speed_percent <= 100 or not 0.5 <= gripper_effort <= 3:
        raise ValueError("Invalid speed percent or gripper effort")
    if gripper_input_m is not None and not 0 <= gripper_input_m <= 0.07:
        raise ValueError("Gripper input must be 0..0.07 m")
    if distro == "foxy" and gripper_input_m is None:
        raise ValueError("Foxy requires explicit gripper input; omission commands closure")
    ros._finite(values_deg.values())
    route = _route(distro)
    start, status, stamp = _sample(distro, route)
    _healthy(status)
    target = start.copy()
    for axis, value in values_deg.items():
        target[axis] = round(start[axis] + value if relative else value, 6)
    ros._joints([math.radians(target[a]) for a in AXES])
    token = uuid4().hex
    with _lock:
        now = time.monotonic()
        _clean(now)
        _plans[token] = Plan(distro, start, target, stamp, speed_percent, gripper_input_m,
                             gripper_effort, route, now + PLAN_SECONDS)
    return {"plan_id": token, "valid_seconds": PLAN_SECONDS, "distro": distro, "topic": route[2],
            "relative": relative, "start_deg": start.copy(), "target_deg": target.copy(),
            "speed_percent": speed_percent, "gripper_input_m": gripper_input_m,
            "gripper_effort": gripper_effort if gripper_input_m is not None else None}


def ros_apply_joint_target(plan_id: str) -> dict:
    """Recheck all six joint positions, status and driver routing, then publish the previewed command once. A timeout leaves the command outcome unknown. Read target feedback before issuing another move."""
    require_owner("ros")
    if not _sending.acquire(blocking=False):
        raise RuntimeError("Another planned ROS joint submission is in progress")
    try:
        with _lock:
            _clean(time.monotonic())
            plan = _plans.get(plan_id)
            if plan is None or plan.state != "planned":
                raise ValueError("Unknown, expired or already used plan")
            plan.state = "checking"
        try:
            if _route(plan.distro) != plan.route:
                raise RuntimeError("The route to the planned arm changed")
            current, status, stamp = _sample(plan.distro, plan.route)
            _healthy(status)
            if stamp <= plan.stamp_ns or time.monotonic() >= plan.expires:
                raise RuntimeError("The captured plan expired or joint telemetry did not advance")
            if any(abs(current[a] - plan.start[a]) > TOLERANCE_DEG for a in AXES):
                raise RuntimeError("A measured joint changed since preview; prepare a new target")
            if plan.distro == "foxy":
                positions = [plan.target[a] * 1000 / FOXY_COMMAND_MILLIDEG_PER_RAD for a in AXES]
            else:
                positions = [math.radians(plan.target[a]) for a in AXES]
            names = [f"joint{i}" for i in (range(6) if plan.distro == "foxy" else range(1, 7))]
            if plan.gripper is not None:
                positions.append(plan.gripper)
                names.append("joint6" if plan.distro == "foxy" else "gripper")
            message = {"name": names, "position": positions,
                       "velocity": [0.0] * 6 + [float(plan.speed)],
                       "effort": [0.0] * 6 + [float(plan.effort)]}
        except Exception:
            with _lock:
                plan.state = "rejected"
            raise
        with _lock:
            plan.state = "publishing"
            plan.stamp_ns = stamp
        try:
            receipt = ros._publish(plan.distro, plan.route[2], "sensor_msgs/JointState", message)
            if receipt.get("published_once") is not True:
                raise RuntimeError("Missing single-publication receipt; inspect feedback")
        except Exception:
            with _lock:
                plan.state = "outcome_unknown"
            raise
        with _lock:
            plan.state = "published"
        return {"plan_id": plan_id, **receipt, "target_deg": plan.target.copy()}
    finally:
        _sending.release()


def ros_target_feedback(plan_id: str) -> dict:
    """Compare a submitted plan to fresh physical joint feedback in degrees. at_joint_target requires both stationary healthy status and all six angles within tolerance. Gripper input is not part of the joint arrival test."""
    with _lock:
        _clean(time.monotonic())
        plan = _plans.get(plan_id)
        if plan is None or plan.state not in ("published", "outcome_unknown"):
            raise ValueError("There is no completed publication attempt for this plan")
    if _route(plan.distro) != plan.route:
        raise RuntimeError("The route to the planned arm changed")
    current, status, stamp = _sample(plan.distro, plan.route)
    if stamp <= plan.stamp_ns:
        raise RuntimeError("No newer joint sample has been observed since submission")
    try:
        _healthy(status)
        stationary = True
    except RuntimeError:
        stationary = False
    errors = {a: round(current[a] - plan.target[a], 6) for a in AXES}
    return {"plan_id": plan_id, "submission": plan.state, "arm_status": status,
            "target_deg": plan.target.copy(), "measured_deg": current, "error_deg": errors,
            "tolerance_deg": TOLERANCE_DEG, "joint_timestamp_ns": stamp,
            "at_joint_target": stationary and all(abs(e) <= TOLERANCE_DEG for e in errors.values())}


def register(server):
    for tool in (ros_plan_joint_target, ros_apply_joint_target, ros_target_feedback):
        server.tool()(tool)
