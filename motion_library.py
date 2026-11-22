"""Named, versioned PiPER paths. No background runner and no automatic replay."""
from __future__ import annotations

import hashlib
import json
import math
import os
import tempfile
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Annotated, Literal
from uuid import uuid4

from pydantic import BaseModel, ConfigDict, Field

from sdk_motion import AXES, pose_args, value_of
from sdk_targets import JOINTS

Speed = Annotated[int, Field(ge=1, le=100, strict=True)]
Repeats = Annotated[int, Field(ge=1, le=100, strict=True)]
Finite = Annotated[float, Field(allow_inf_nan=False, strict=True)]
Name = Annotated[str, Field(min_length=1, max_length=96)]


class Waypoint(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)
    mode: Literal["J", "P", "L"]
    values: Annotated[list[Finite], Field(min_length=6, max_length=6)]
    speed_percent: Speed


Points = Annotated[list[Waypoint], Field(min_length=1, max_length=1024)]
Triple = tuple[Finite, Finite, Finite]
Stroke = Annotated[list[tuple[Finite, Finite]], Field(min_length=2, max_length=1022)]
Strokes = Annotated[list[Stroke], Field(min_length=1, max_length=256)]


def _directory():
    return Path(os.environ.get("ARMROBOT_PATH_LIBRARY", Path.home() / ".codex" / "armrobot-paths")).expanduser()


def _canonical(data):
    return json.dumps(data, ensure_ascii=False, separators=(",", ":"), sort_keys=True, allow_nan=False).encode("utf-8")


def _file(name):
    if not isinstance(name, str) or not 1 <= len(name) <= 96 or name != name.strip() or not name.isprintable():
        raise ValueError("Path name must be printable, nonempty and at most 96 characters")
    return _directory() / ("path-" + hashlib.sha256(name.encode("utf-8")).hexdigest() + ".json")


@contextmanager
def _library_lock(folder):
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / ".library.lock").open("a+b") as lock:
        if os.name == "nt":
            import msvcrt
            lock.seek(0)
            msvcrt.locking(lock.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl
            fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            yield
        finally:
            if os.name == "nt":
                lock.seek(0)
                msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(lock, fcntl.LOCK_UN)


def _record(name, points):
    if not 1 <= len(points) <= 1024:
        raise ValueError("Use 1..1024 waypoints")
    checked = [Waypoint.model_validate(point) for point in points]
    for point in checked:
        if point.mode == "J":
            if any(abs(v) > 2147483.647 for v in point.values):
                raise ValueError("Joint angle cannot be represented in SDK units")
        elif any(abs(v) > 2147483.647 for v in point.values):
            raise ValueError("Cartesian coordinate cannot be represented in SDK units")
    data = {"schema_version": 1, "name": name, "points": [p.model_dump() for p in checked]}
    return {**data, "revision": hashlib.sha256(_canonical(data)).hexdigest()}


def _load(file):
    raw = json.loads(file.read_text(encoding="utf-8"))
    if raw.get("schema_version") != 1 or _file(raw["name"]) != file:
        raise ValueError("Unknown path format or identity")
    record = _record(raw["name"], raw["points"])
    if record["revision"] != raw.get("revision"):
        raise ValueError("Stored path revision does not match its contents")
    return record


def path_list() -> dict:
    """List locally saved path names, waypoint counts and revisions. Reads no device."""
    records = []
    for file in _directory().glob("path-*.json"):
        try:
            records.append(_load(file))
        except FileNotFoundError:
            continue  # A concurrent version-checked delete removed this entry.
    return {"paths": sorted(({"name": r["name"], "revision": r["revision"],
                              "waypoints": len(r["points"])} for r in records), key=lambda r: r["name"])}


def path_save(name: Name, points: Points, expected_revision: str | None = None) -> dict:
    """Create or edit a named JSON path. Each point has mode J/P/L, six absolute values, and an integer speed_percent. J uses degrees; P/L use XYZ millimetres and RX/RY/RZ degrees. Updating an existing path requires its current revision."""
    file = _file(name)
    record = _record(name, points)
    with _library_lock(file.parent):
        current = _load(file)["revision"] if file.exists() else None
        if current != expected_revision:
            raise ValueError("Path revision changed; retrieve it before saving an edit")
        temp = None
        try:
            with tempfile.NamedTemporaryFile(dir=file.parent, prefix="path-save-", suffix=".tmp", delete=False) as out:
                temp = Path(out.name)
                out.write(_canonical(record))
                out.flush()
                os.fsync(out.fileno())
            os.replace(temp, file)
        finally:
            if temp is not None:
                temp.unlink(missing_ok=True)
    return {"name": name, "revision": record["revision"], "waypoints": len(points)}


def path_delete(name: Name, expected_revision: str) -> dict:
    """Remove exactly the specified saved revision. Active runs retain their private snapshot; use path_cancel to cancel one."""
    file = _file(name)
    with _library_lock(file.parent):
        record = _load(file)
        if record["revision"] != expected_revision:
            raise ValueError("Path revision changed; retrieve it before deletion")
        file.unlink()
    return {"deleted": True, "name": name, "revision": expected_revision}


def _drawing_points(strokes, plane, origin, rpy, lift, speed):
    # Right-handed mappings from drawing (u,v) to base-frame axes and the pen-lift normal.
    frames = {"XY": (0, 1, 2, 1), "XZ": (0, 2, 1, -1), "YZ": (1, 2, 0, 1)}
    if plane not in frames or len(origin) != 3 or len(rpy) != 3:
        raise ValueError("Use a named base-frame plane, XYZ origin and fixed RPY")
    if not all(math.isfinite(v) for v in (*origin, *rpy, lift)) or lift <= 0.5:
        raise ValueError("Finite inputs and a pen lift greater than the 0.5 mm arrival tolerance are required")
    if not strokes or len(strokes) > 256 or sum(len(s) + 2 for s in strokes) > 1024:
        raise ValueError("Use 1..256 strokes and at most 1024 generated waypoints")
    u, v, perpendicular, sign = frames[plane]
    points = []
    spans = []
    for stroke in strokes:
        if len(stroke) < 2 or any(len(p) != 2 or not all(math.isfinite(n) for n in p) for p in stroke):
            raise ValueError("Each stroke needs at least two finite (u,v) points in millimetres")
        start = len(points) + 1
        vertices = [(stroke[0], True)] + [(p, False) for p in stroke] + [(stroke[-1], True)]
        for (du, dv), raised in vertices:
            xyz = list(origin)
            xyz[u] += du
            xyz[v] += dv
            if raised:
                xyz[perpendicular] += sign * lift
            native = pose_args([*xyz, *rpy])
            values = [native[a] / 1000 for a in AXES]
            point = Waypoint(mode="L", speed_percent=speed, values=values).model_dump()
            if len(points) >= start and points[-1]["values"] == values:
                raise ValueError("Consecutive vertices collapse at the SDK's 0.001 mm resolution")
            points.append(point)
        height = points[start-1]["values"][perpendicular] - points[start]["values"][perpendicular]
        if abs(round(height * 1000)) <= 500:
            raise ValueError("Quantized pen lift must exceed the 0.5 mm arrival tolerance")
        spans.append({"approach": start, "pen_down": start + 1,
                      "last_contact": len(points) - 1, "pen_up": len(points)})
    normal = [0, 0, 0]
    normal[perpendicular] = sign
    return points, spans, normal


@dataclass
class Run:
    id: str
    record: dict
    repeat: int
    generation: int
    completed: int = 0
    phase: str = "ready"
    joint_plan: str | None = None
    after: float = 0.0
    last_feedback: dict | None = None
    reason: str | None = None
    cancelled: threading.Event = field(default_factory=threading.Event)

    @property
    def total(self):
        return self.repeat * len(self.record["points"])

    def point(self, number):
        return self.record["points"][(number - 1) % len(self.record["points"])]

    def summary(self):
        phase = "cancelled" if self.cancelled.is_set() else self.phase
        return {"run_id": self.id, "name": self.record["name"], "revision": self.record["revision"],
                "phase": phase, "completed_steps": self.completed, "total_steps": self.total,
                "next_step": self.completed + 1 if phase == "ready" else None,
                "pending_step": self.completed + 1 if phase in ("awaiting_feedback", "outcome_unknown") else None,
                "reason": self.reason, "last_feedback": self.last_feedback}


def _pose_feedback(ops, point, after):
    pose = ops["sdk_read"](operation="GetArmEndPoseMsgs")
    status = ops["sdk_read"](operation="GetArmStatus")
    now = time.monotonic()
    groups = pose.get("axis_group_monotonic")
    stamp = status.get("status_monotonic")
    def recent(value):
        return type(value) in (float, int) and value > after and 0 <= now - value <= 1
    fresh = isinstance(groups, list) and len(groups) == 3 and all(recent(v) for v in groups) and recent(stamp)
    raw = pose["result"]["end_pose"]
    measured = [raw[axis + "_axis"] / 1000 for axis in AXES]
    if not all(math.isfinite(v) for v in measured):
        raise ValueError("Non-finite Cartesian feedback")
    error = [actual - target for actual, target in zip(measured, point["values"])]
    error[3:] = [(v + 180) % 360 - 180 for v in error[3:]]
    state = status["result"]["arm_status"]
    normal = value_of(state["arm_status"]) == 0 and state["err_code"] == 0
    stationary = value_of(state["motion_status"]) == 0
    mode = 0 if point["mode"] == "P" else 2
    correct_mode = value_of(state["ctrl_mode"]) == 1 and value_of(state["mode_feed"]) == mode
    close = all(abs(v) <= tol for v, tol in zip(error, (0.5, 0.5, 0.5, 0.1, 0.1, 0.1)))
    return {"arrival_verified": bool(fresh and normal and stationary and correct_mode and close),
            "measured_mm_deg": measured, "error_mm_deg": error, "all_new_and_fresh": fresh,
            "normal": normal, "stationary": stationary, "expected_mode": correct_mode}


def _joint_already_here(ops, point):
    reading = ops["sdk_read"](operation="GetArmJointMsgs")
    report = ops["sdk_read"](operation="GetArmStatus")
    status = report["result"]["arm_status"]
    now = time.monotonic()
    groups = reading.get("axis_group_monotonic")
    if not isinstance(groups, list) or len(groups) != 3:
        return False
    stamps = [*groups, report.get("status_monotonic")]
    fresh = all(type(t) in (int, float) and 0 <= now - t <= 1 for t in stamps)
    joint = reading["result"]["joint_state"]
    return (fresh and value_of(status["ctrl_mode"]) in (0, 1) and value_of(status["arm_status"]) == 0
            and status["err_code"] == 0 and value_of(status["motion_status"]) == 0
            and all(joint[f"joint_{i}"] == round(v * 1000) for i, v in enumerate(point["values"], 1)))


def register(server, session):
    ops = server.operations
    runs: dict[str, Run] = {}
    active = None
    ownership = threading.Lock()

    def cancel_current(reason):
        with ownership:
            if active and active.phase != "complete":
                active.reason = reason
                active.cancelled.set()

    session.cancel_path_run = cancel_current
    server.tool()(path_list)
    server.tool()(path_save)
    server.tool()(path_delete)

    @server.tool()
    def path_capture_point(mode: Literal["J", "P", "L"], speed_percent: Speed) -> dict:
        """Record the current stationary arm position as one reusable teaching waypoint. Reads six named values and per-group feedback in the open SDK session. Add the returned point to path_save."""
        with session.lock:
            if session.pipe is None:
                raise RuntimeError("Open the SDK connection before capturing a waypoint")
            joint_mode = mode == "J"
            reading = ops["sdk_read"](operation="GetArmJointMsgs" if joint_mode else "GetArmEndPoseMsgs")
            report = ops["sdk_read"](operation="GetArmStatus")
            now = time.monotonic()
            groups = reading.get("axis_group_monotonic")
            if not isinstance(groups, list) or len(groups) != 3:
                raise ValueError("The three measurement groups are missing")
            stamps = [*groups, report.get("status_monotonic")]
            if not all(type(t) in (float, int) and 0 <= now - t <= 1 for t in stamps):
                raise ValueError("Capturing a waypoint requires fresh joint or pose groups and status")
            state = report["result"]["arm_status"]
            if value_of(state["arm_status"]) != 0 or state["err_code"] != 0 or value_of(state["motion_status"]) != 0:
                raise ValueError("Recording requires stationary and healthy feedback")
            if joint_mode:
                raw = reading["result"]["joint_state"]
                values = [raw[f"joint_{i}"] / 1000 for i in range(1, 7)]
            else:
                raw = reading["result"]["end_pose"]
                values = [raw[a + "_axis"] / 1000 for a in AXES]
            point = Waypoint(mode=mode, values=values, speed_percent=speed_percent)
            return {"point": point.model_dump(), "motion_sent": False}

    def preview_points(points):
        for point in points:
            if point["mode"] in ("P", "L"):
                ops["sdk_move_pose"](pose_mm_deg=point["values"], mode="point" if point["mode"] == "P" else "linear",
                                     speed_percent=point["speed_percent"], execute=False)

    def preview(name, repeat):
        if type(repeat) is not int or not 1 <= repeat <= 100:
            raise ValueError("Repeat must be an integer from 1 to 100")
        record = _load(_file(name))
        total = len(record["points"]) * repeat
        if total > 4096:
            raise ValueError("A run supports up to 4096 total steps")
        preview_points(record["points"])
        return record, total

    @server.tool()
    def path_preview(name: Name, repeat: Repeats = 1) -> dict:
        """Preview the full saved path, repeat count, units and per-point speeds. Device limits, inverse kinematics and clearance depend on the live setup."""
        record, total = preview(name, repeat)
        return {**record, "repeat": repeat, "total_steps": total, "motion_sent": False,
                "joint_units": "degrees", "pose_units": "mm, mm, mm, deg, deg, deg",
                "swept_path_collision_checked": False}

    @server.tool()
    def path_drawing(strokes_mm: Strokes, plane: Literal["XY", "XZ", "YZ"],
                     origin_xyz_mm: Triple, rpy_deg: Triple,
                     lift_mm: Annotated[float, Field(gt=0.5, allow_inf_nan=False)], speed_percent: Speed,
                     save_as: Name | None = None, expected_revision: str | None = None) -> dict:
        """Convert 2D strokes in millimetres to absolute MoveL targets, without opening or moving the arm. The plane axes define the positive pen lift by the right-hand rule (XY:+Z, XZ:-Y, YZ:+X). Each stroke approaches at lift height, lowers, traces, and lifts. Supply save_as to save and preview the revision, or use the generated points with path_save."""
        if save_as is None and expected_revision is not None:
            raise ValueError("A revision can be supplied only when saving a named drawing")
        points, spans, normal = _drawing_points(strokes_mm, plane, origin_xyz_mm, rpy_deg, lift_mm, speed_percent)
        preview_points(points)
        result = {"points": points, "waypoints": len(points), "plane": plane, "normal_xyz": normal,
                  "origin_xyz_mm": list(origin_xyz_mm), "lift_mm": lift_mm, "stroke_steps": spans,
                  "motion_sent": False, "swept_path_collision_checked": False}
        if save_as is not None:
            saved = path_save(save_as, points, expected_revision)
            result.update(name=save_as, revision=saved["revision"])
        return result

    @server.tool()
    def path_start(name: Name, revision: str, repeat: Repeats = 1) -> dict:
        """Create a run from the previewed revision in the currently open SDK session. Sends no motion. Every waypoint requires a numbered path_advance call."""
        nonlocal active
        record, _ = preview(name, repeat)
        if revision != record["revision"]:
            raise ValueError("Saved revision changed; preview the path again")
        with session.lock, ownership:
            if session.pipe is None:
                raise RuntimeError("Open the SDK session before starting a path")
            if active and not active.cancelled.is_set() and active.phase != "complete":
                raise RuntimeError("Another path run is active; inspect or cancel it first")
            active = Run(uuid4().hex, record, repeat, session.generation)
            runs[active.id] = active
            if len(runs) > 128:
                del runs[next(iter(runs))]
            return active.summary()

    def resolve(run_id):
        with ownership:
            if run_id not in runs:
                raise ValueError("Unknown path run in this server process")
            return runs[run_id]

    def connected(run):
        if run.phase != "complete" and not run.cancelled.is_set() and (run.generation != session.generation or session.pipe is None):
            run.reason = "SDK session closed or changed"
            run.cancelled.set()
        return not run.cancelled.is_set()

    def observe(run, number):
        point = run.point(number)
        if point["mode"] == "J":
            if run.joint_plan is None:
                return {"arrival_verified": _joint_already_here(ops, point), "no_motion_needed": True}
            return ops["sdk_target_feedback"](plan_id=run.joint_plan)
        return _pose_feedback(ops, point, run.after)

    @server.tool()
    def path_feedback(run_id: str) -> dict:
        """Read a path run. For the pending step, verify fresh arrivals. This tool never issues another point, including after failure."""
        with session.lock:
            run = resolve(run_id)
            if connected(run) and run.phase in ("awaiting_feedback", "outcome_unknown") and (
                run.point(run.completed + 1)["mode"] != "J" or run.joint_plan is not None
            ):
                data = observe(run, run.completed + 1)
                if run.phase == "outcome_unknown":
                    data = {**data, "at_target_reading": data.get("arrival_verified") is True,
                            "arrival_verified": False}
                run.last_feedback = data
                if data.get("arrival_verified") is True and run.phase == "awaiting_feedback":
                    run.completed += 1
                    run.phase = "complete" if run.completed == run.total else "ready"
            return run.summary()

    @server.tool()
    def path_advance(run_id: str, step: Annotated[int, Field(ge=1, le=4096, strict=True)]) -> dict:
        """Send at most one numbered waypoint. Call path_feedback until arrival before requesting the next number. Duplicate attempts, cancelled runs and uncertain outcomes cannot dispatch."""
        with session.lock:
            run = resolve(run_id)
            if not connected(run) or run.phase != "ready" or step != run.completed + 1:
                raise ValueError("Run cannot dispatch this step; read path_feedback")
            if run.completed and observe(run, run.completed).get("arrival_verified") is not True:
                raise RuntimeError("The arm no longer verifies at the previous waypoint")
            point = run.point(step)
            run.last_feedback = None
            run.joint_plan = None
            run.phase = "planning"
            try:
                if point["mode"] == "J":
                    try:
                        plan = ops["sdk_plan_joint_target"](values_deg=dict(zip(JOINTS, point["values"])),
                                                            relative=False, speed_percent=point["speed_percent"])
                    except (ValueError, RuntimeError) as exc:
                        if "Rounded target already matches measured position" not in str(exc) or not _joint_already_here(ops, point):
                            raise
                        run.completed += 1
                        run.last_feedback = {"arrival_verified": True, "no_motion_needed": True}
                        run.phase = "complete" if run.completed == run.total else "ready"
                        return run.summary()
                    run.joint_plan = plan["plan_id"]
                if run.cancelled.is_set():
                    return run.summary()
                run.phase = "outcome_unknown"
                if point["mode"] == "J":
                    receipt = ops["sdk_apply_joint_target"](plan_id=run.joint_plan)
                    success = receipt.get("state") == "submitted" and receipt.get("target_frames") == 3
                else:
                    receipt = ops["sdk_move_pose"](pose_mm_deg=point["values"], mode="point" if point["mode"] == "P" else "linear",
                                                   speed_percent=point["speed_percent"], execute=True)
                    success = receipt.get("ok") is True
                run.after = time.monotonic()
                if success:
                    run.phase = "awaiting_feedback"
                else:
                    run.reason = "Incomplete dispatch receipt; inspect feedback and cancel the run"
                return {**run.summary(), "receipt": receipt}
            except Exception as exc:
                run.after = time.monotonic()
                if run.phase == "planning":
                    run.phase = "failed"
                run.reason = str(exc)
                raise

    @server.tool()
    def path_cancel(run_id: str) -> dict:
        """Cancel all unsent steps of this run. A point already transmitted may still move; use the separate native stop when a physical stop is requested."""
        run = resolve(run_id)
        with ownership:
            if run.phase != "complete":
                run.reason = "Cancelled by operator"
                run.cancelled.set()
            return run.summary()
