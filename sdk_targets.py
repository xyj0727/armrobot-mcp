"""Single-use joint targets in degrees, backed by timestamped per-axis CAN feedback."""
import math
import time
from typing import Annotated, Literal
from uuid import uuid4

from pydantic import Field

from sdk_backend import settings
from sdk_worker import call, joint_target

JOINTS = tuple(f"J{i}" for i in range(1, 7))
Joint = Literal["J1", "J2", "J3", "J4", "J5", "J6"]
Degrees = Annotated[float, Field(allow_inf_nan=False, strict=True)]
Percent = Annotated[int, Field(ge=1, le=100, strict=True)]
TOLERANCE = 100  # Native mdeg, for stationary drift and arrival checks.


def snapshot(arm, feedback):
    with feedback.lock:
        now = time.monotonic()
        age = {key: now - feedback.joints[key][1] if key in feedback.joints else None for key in JOINTS}
        status = arm.GetArmStatus().arm_status
        drives = arm.GetArmLowSpdInfoMsgs()
        return {"angles": {k: val for k, (val, _) in feedback.joints.items()},
                "ages": age, "status_age": now - feedback.status_received if feedback.status_received is not None else None,
                "last_sample": {k: stamp for k, (_, stamp) in feedback.joints.items()},
                "last_status": feedback.status_received, "control": int(status.ctrl_mode), "mode": int(status.mode_feed),
                "normal": int(status.arm_status) == 0 and status.err_code == 0,
                "stationary": int(status.motion_status) == 0,
                "drives_enabled": all(getattr(drives, f"motor_{i}").foc_status_code == 0x40
                                     for i in range(1, 7)),
                "drive_ages": feedback.drive_ages()}


def fresh(ages):
    return all(x is not None and 0 <= x <= 1.0 for x in ages)


def prepare_state(arm, feedback, require_enabled=False):
    state = snapshot(arm, feedback)
    if not fresh([state["status_age"], *state["ages"].values()]):
        raise RuntimeError("Planning requires status and fresh feedback for each joint pair (1 s).")
    if not state["normal"] or not state["stationary"] or state["control"] not in (0, 1):
        raise RuntimeError("Expected stationary, healthy PiPER in standby or CAN control.")
    if require_enabled and (not state["drives_enabled"] or not fresh(state["drive_ages"].values())):
        raise RuntimeError("All six drives need fresh, healthy enable feedback before applying.")
    return state


def validate_target(arm, feedback, targets):
    with feedback.lock:
        for i, axis in enumerate(JOINTS, 1):
            joint_target(arm, feedback, i, targets[axis] / 1000)


def joint_plan(arm, protocol, bus, feedback, values_deg, relative, speed_percent):
    if not values_deg or not set(values_deg).issubset(JOINTS):
        raise ValueError("Provide at least one of J1 through J6.")
    if type(relative) is not bool or type(speed_percent) is not int or not 1 <= speed_percent <= 100:
        raise ValueError("Use explicit relative true/false and integer speed_percent 1..100.")
    for axis, value in values_deg.items():
        if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 2147483.647:
            raise ValueError(f"{axis} must be finite degrees representable in the protocol.")
    prepare_state(arm, feedback)
    with feedback.lock:
        need_query = len(feedback.limits) != 6
    if need_query:
        call(arm, protocol, bus, feedback, "SearchAllMotorMaxAngleSpd", {})
        until = time.monotonic() + 1
        while time.monotonic() < until:
            with feedback.lock:
                if len(feedback.limits) == 6:
                    break
            time.sleep(.01)
    state = prepare_state(arm, feedback)
    start = state["angles"]
    targets = start.copy()
    for axis, value in values_deg.items():
        targets[axis] = round(value * 1000) + (start[axis] if relative else 0)
    validate_target(arm, feedback, targets)
    if targets == start:
        raise ValueError("Rounded target already matches measured position (0.001 degree units).")
    return {"start_mdeg": start, "target_mdeg": targets, "speed_percent": speed_percent,
            "relative": relative, "requested_deg": dict(values_deg), "limits_queried": need_query,
            "drives_enabled_at_plan": state["drives_enabled"] and fresh(state["drive_ages"].values())}


def delta_check(state, start):
    if any(abs(state["angles"][axis] - start[axis]) > TOLERANCE for axis in JOINTS):
        raise RuntimeError("A joint moved more than 0.1 degrees after planning. Read the arm and make a new plan.")


def program_joint_mode(arm, protocol, bus, feedback, plan):
    start, targets = plan["start_mdeg"], plan["target_mdeg"]
    delta_check(prepare_state(arm, feedback, True), start)
    validate_target(arm, feedback, targets)
    mode = {"ctrl_mode": 1, "move_mode": 1, "move_spd_rate_ctrl": plan["speed_percent"], "is_mit_mode": 0}
    call(arm, protocol, bus, feedback, "MotionCtrl_2", mode)
    mode_sent = time.monotonic()
    until = mode_sent + 1.2
    while time.monotonic() < until:
        state = snapshot(arm, feedback)
        if (state["last_status"] is not None and state["last_status"] > mode_sent
                and state["control"] == 1 and state["mode"] == 1):
            break
        time.sleep(.01)
    else:
        raise RuntimeError("Mode/speed frame submitted, new CAN/MOVE J feedback missing. No target was sent.")


def apply(arm, protocol, bus, feedback, plan):
    try:
        program_joint_mode(arm, protocol, bus, feedback, plan)
    except Exception as exc:
        return {"target_not_submitted": True, "reason": str(exc)}
    # Keep receive callbacks out of the short last-check + three-frame submission window.
    with feedback.lock:
        try:
            delta_check(prepare_state(arm, feedback, True), plan["start_mdeg"])
        except Exception as exc:
            return {"target_not_submitted": True, "reason": str(exc)}
        args = {f"joint_{i}": plan["target_mdeg"][axis] for i, axis in enumerate(JOINTS, 1)}
        result = call(arm, protocol, bus, feedback, "JointCtrl", args)
        if result["frames_sent"] != 3:
            raise RuntimeError(f"Unexpected joint target frame count {result['frames_sent']}. Inspect feedback.")
        after = time.monotonic()
    return {"mode_feedback_verified": True, "programmed_speed_percent": plan["speed_percent"],
            "speed_readback_available": False, "mode_frames": 1, "target_frames": result["frames_sent"],
            "sent_after": after, "arrival_verified": False}


def observe(arm, protocol, bus, feedback, plan, after, acknowledged):
    state = snapshot(arm, feedback)
    target = plan["target_mdeg"]
    readback = {axis: v / 1000 for axis, v in state["angles"].items()}
    error = {axis: (state["angles"][axis] - target[axis]) / 1000 for axis in readback}
    new_samples = (state["last_status"] is not None and state["last_status"] > after and
                   all(state["last_sample"].get(axis, 0) > after for axis in JOINTS))
    current = fresh([state["status_age"], *state["ages"].values()])
    def tolerance(axis):
        travel = abs(target[axis] - plan["start_mdeg"][axis])
        return min(TOLERANCE, travel / 2) if travel else TOLERANCE
    at_position = (len(error) == 6 and new_samples and current and state["normal"] and state["stationary"]
                   and state["control"] == 1 and state["mode"] == 1 and
                   all(abs(state["angles"][axis] - target[axis]) <= tolerance(axis) for axis in JOINTS))
    return {"at_target": at_position, "arrival_verified": bool(at_position and acknowledged),
            "current_deg": readback, "error_deg": error, "angle_age_seconds": state["ages"],
            "status_age_seconds": state["status_age"], "all_samples_after_submit_attempt": new_samples,
            "all_samples_fresh": current, "stationary": state["stationary"], "normal": state["normal"]}


WORKER_ACTIONS = {"__plan_joint_target": joint_plan, "__apply_joint_target": apply, "__joint_target_feedback": observe}


def register(server, session):
    # Session.lock serializes prepare/submit with close and every low-level SDK operation.
    plans = {}

    @server.tool()
    def sdk_plan_joint_target(values_deg: dict[Joint, Degrees], relative: bool = False, *, speed_percent: Percent) -> dict:
        """Prepare a direct SDK joint target. Keep unspecified axes at fresh feedback angles. Supply absolute degrees or relative deltas and the intended speed percent. May query missing limits. No motion or enable command is sent."""
        with session.lock:
            result = session.call("__plan_joint_target", dict(values_deg=values_deg, relative=relative, speed_percent=speed_percent))
            now = time.monotonic()
            for old, record in list(plans.items()):
                if now > record["expires"] + 3600:
                    del plans[old]
            token = uuid4().hex
            plans[token] = {"plan": result, "generation": session.generation, "identity": settings(),
                            "expires": now + 120, "state": "planned"}
            return {"plan_id": token, "expires_in_seconds": 120, "speed_percent": speed_percent,
                    "relative": relative, "requested_deg": values_deg, "limits_queried": result["limits_queried"],
                    "start_deg": {k: v / 1000 for k, v in result["start_mdeg"].items()},
                    "target_deg": {k: v / 1000 for k, v in result["target_mdeg"].items()},
                    "drives_enabled_at_plan": result["drives_enabled_at_plan"]}

    @server.tool()
    def sdk_apply_joint_target(plan_id: str) -> dict:
        """Apply an operator-requested SDK joint target once at the planned speed. Check site clearance before execution. An adapter receipt is followed by sdk_target_feedback to verify position."""
        with session.lock:
            record = plans.get(plan_id)
            if not record or record["state"] != "planned" or time.monotonic() > record["expires"]:
                raise ValueError("Unknown, expired or consumed joint plan. Inspect feedback before planning another movement.")
            if session.generation != record["generation"] or session.pipe is None:
                raise RuntimeError("SDK connection changed since planning; read feedback and create a new plan.")
            record["attempted"] = time.monotonic()
            record["state"] = "outcome_unknown"
            result = session.call("__apply_joint_target", {"plan": record["plan"]})
            if result.get("target_not_submitted"):
                record["state"] = "target_not_submitted"
                raise RuntimeError(result["reason"])
            record["state"] = "submitted"
            record["attempted"] = result.pop("sent_after")
            return {"plan_id": plan_id, "state": record["state"], **result}

    @server.tool()
    def sdk_target_feedback(plan_id: str) -> dict:
        """Read each joint and compare with a previously attempted direct SDK target. Missing, stale or pre-submit data cannot establish arrival. This tool sends no command."""
        with session.lock:
            record = plans.get(plan_id)
            if not record or record["state"] == "planned":
                raise ValueError("No submission attempt for this joint plan.")
            if settings() != record["identity"]:
                raise RuntimeError("Reopen the same SDK protocol/channel/backend to inspect this plan.")
            same_session = session.generation == record["generation"]
            result = session.call("__joint_target_feedback", {"plan": record["plan"], "after": record["attempted"],
                                  "acknowledged": record["state"] == "submitted" and same_session})
            return {"plan_id": plan_id, "dispatch_state": record["state"], "same_session": same_session, **result}
