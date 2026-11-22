"""PiPER ROS driver tools for the official Noetic/Foxy branches."""

from __future__ import annotations

import atexit
import base64
import json
import math
import os
import re
import subprocess
import threading
from pathlib import Path
from typing import Annotated, Literal

from control_owner import require_owner
from pydantic import Field

ROOT = Path(__file__).resolve().parent
CATALOG = json.loads((ROOT / "ros_catalog.json").read_text("utf-8"))
Distro = Literal["noetic", "foxy"]
Timeout = Annotated[float, Field(ge=1, le=60, allow_inf_nan=False)]
Percent = Annotated[int, Field(ge=1, le=100)]
Width = Annotated[float, Field(ge=0, le=0.07, allow_inf_nan=False)]
Effort = Annotated[float, Field(ge=0.5, le=3, allow_inf_nan=False)]
Scale = Annotated[float, Field(gt=0, le=1, allow_inf_nan=False)]
Vector = Annotated[list[float], Field(min_length=6, max_length=6)]

FEEDBACK = {
    "joint_states_single": "sensor_msgs/JointState",
    "arm_status": "piper_msgs/PiperStatusMsg",
    "end_pose": "geometry_msgs/PoseStamped",
    "end_pose_euler": "piper_msgs/PiperEulerPose",
    "mujoco_joint_states_pub": "sensor_msgs/JointState",
}
SERVICES = {
    "enable_srv": "piper_msgs/Enable",
    "stop_srv": "std_srvs/Trigger",
    "reset_srv": "std_srvs/Trigger",
    "block_arm": "std_srvs/SetBool",
    "go_zero_srv": "piper_msgs/GoZero",
    "gripper_srv": "piper_msgs/Gripper",
}
PARAMS = {"can_port", "gripper_exist", "auto_enable", "rviz_ctrl_flag", "gripper_val_mutiple"}
LIMITS_DEG = [(-154, 154), (0, 195), (-175, 0), (-100, 112), (-75, 75), (-170, 170)]
JOBS_LOCK = threading.Lock()
JOBS: dict[str, subprocess.Popen] = {}
WORKER = (ROOT / "ros_worker.py").read_bytes()
# Encoding avoids multiline argument handling differences across WSL versions.
BOOT = (
    "import base64;exec(compile(base64.b64decode('"
    + base64.b64encode(WORKER).decode()
    + "'),'ros_worker.py','exec'))"
)


def _cfg(distro, suffix):
    return os.getenv("PIPER_ROS_" + distro.upper() + "_" + suffix, "").strip()


def _name(distro, leaf):
    namespace = _cfg(distro, "NAMESPACE").strip("/")
    if namespace and not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*", namespace):
        raise ValueError("Invalid configured ROS namespace")
    return "/" + "/".join(part for part in (namespace, leaf) if part)


def _launch_args(distro, req):
    setup = _cfg(distro, "SETUP")
    if not setup.startswith("/") or "\x00" in setup:
        raise RuntimeError(
            "Set PIPER_ROS_"
            + distro.upper()
            + "_SETUP to the absolute Linux path to the trusted built workspace setup.bash"
        )
    args = [
        "/bin/bash",
        "-c",
        'source "$1" >&2 || exit $?; shift; exec "$@"',
        "piper-ros-env",
        setup,
        "python3",
        "-c",
        BOOT,
        json.dumps({"distro": distro, **req}, allow_nan=False),
    ]
    if os.name == "nt":
        instance = _cfg(distro, "WSL_DISTRO")
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", instance):
            raise RuntimeError(
                "Set PIPER_ROS_" + distro.upper() + "_WSL_DISTRO to the installed WSL distribution name"
            )
        args = ["wsl.exe", "--distribution", instance, "--exec", *args]
    return args


def _call(distro, op, *, timeout=8, **kwargs):
    if op in {"publish", "service", "param_set"} or (op == "param_cli" and kwargs["argv"][2] == "set"):
        require_owner("ros")
    args = _launch_args(distro, dict(op=op, timeout=timeout, **kwargs))
    try:
        result = subprocess.run(
            args,
            check=False,
            capture_output=True,
            encoding="utf-8",
            errors="replace",
            timeout=2 * timeout + 12,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(
            "ROS request timed out. A submitted command may have executed. Read feedback before proceeding."
        ) from exc
    if result.returncode:
        detail = (result.stderr or result.stdout).strip()[-2400:]
        raise RuntimeError("ROS request failed. " + detail)
    for line in reversed(result.stdout.splitlines()):
        if line.startswith("ARMROBOT_RESULT "):
            return json.loads(line.partition(" ")[2])
    raise RuntimeError("ROS process returned without a result. Check the target environment.")


def _finite(values):
    if not all(math.isfinite(v) for v in values):
        raise ValueError("All coordinates and angles must be finite")


def _joints(values):
    if len(values) != 6:
        raise ValueError("Expected six joint positions in radians")
    _finite(values)
    for idx, (val, (lo, hi)) in enumerate(zip(values, LIMITS_DEG), 1):
        if not math.radians(lo) <= val <= math.radians(hi):
            raise ValueError(f"J{idx} exceeds standard PiPER nominal limits [{lo}, {hi}] degrees")


def _publish(distro, name, typ, data):
    physical_motion = name in {_joint_topic(distro), _name(distro, "pos_cmd")}
    return _call(
        distro,
        "publish",
        name=name,
        type=typ,
        data=data,
        status_topic=_name(distro, "arm_status") if physical_motion else None,
        driver=_name(distro, "piper_ctrl_single_node") if physical_motion else None,
    )


def _service(distro, name, data, *, typ=None, timeout=12):
    if distro == "foxy" and name != "enable_srv":
        raise ValueError("The Foxy driver only provides enable_srv")
    return _call(
        distro,
        "service",
        name=_name(distro, name),
        type=typ or SERVICES[name],
        data=data,
        timeout=timeout,
    )


def _joint_topic(distro):
    # Both official launch files remap to this absolute name, even inside a namespace.
    topic = _cfg(distro, "JOINT_TOPIC") or "/joint_states"
    if not re.fullmatch(r"(/[a-zA-Z][a-zA-Z0-9_]*)+", topic):
        raise ValueError("JOINT_TOPIC must be an absolute ROS topic name")
    return topic


def _launch_command(distro, entry, values):
    files = CATALOG[distro]["launch_files"]
    if entry not in files:
        raise ValueError("Unknown PiPER launch file. See ros_catalog.")
    if not values.keys() <= files[entry].keys():
        raise ValueError("Launch argument is not declared by this file")
    values = dict(values)
    if entry.startswith("piper_description/display") and files[entry].get("model", 1) is None:
        values.setdefault(
            "model", "piper"
        )  # Declared without default, unused in these Noetic launch files.
    if "auto_enable" in files[entry]:
        values.setdefault("auto_enable", "false")
    required = [k for k, default in files[entry].items() if default is None and k not in values]
    if required:
        raise ValueError("Missing required launch arguments: " + ", ".join(required))
    number = r"[-+]?(?:[0-9]+(?:[.][0-9]*)?|[.][0-9]+)"
    path_args = {
        "cfg",
        "world_name",
        "rviz_config",
        "rvizconfig",
        "db_path",
        "moveit_warehouse_database_path",
        "dev",
    }
    for key, value in values.items():
        if key in path_args:
            valid = re.fullmatch(
                r"/?[A-Za-z0-9_][A-Za-z0-9_./-]{0,255}", value
            ) and ".." not in value.split("/")
        elif key == "world_pose":
            valid = re.fullmatch(rf"(?:-[xyzRPY] {number})(?: -[xyzRPY] {number}){{0,5}}", value.strip())
        elif key == "initial_joint_positions":
            valid = re.fullmatch(
                rf"-J joint[1-8] {number}(?: -J joint[1-8] {number}){{0,7}}", value.strip()
            )
        elif key in {"capabilities", "disable_capabilities"}:
            valid = not value or re.fullmatch(
                r"[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z0-9_]+)?(?: [A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z0-9_]+)?)*",
                value,
            )
        else:
            valid = re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,80}", value)
        if not valid:
            raise ValueError(f"Invalid launch argument: {key}")
        if files[entry][key] in {"true", "false"} and value not in {"true", "false"}:
            raise ValueError(f"{key} expects true or false")
    pkg, file = entry.split("/")
    cmd = ["roslaunch"] if distro == "noetic" else ["ros2", "launch"]
    return [*cmd, pkg, file] + [k + ":=" + v for k, v in values.items()]


def _start_job(distro, entry, argv):
    key = distro + ":" + entry
    with JOBS_LOCK:
        if entry.startswith("piper/") and any(
            k.split(":", 1)[1].startswith("piper/") and p.poll() is None for k, p in JOBS.items()
        ):
            raise RuntimeError("A PiPER hardware driver is already supervised by this server")
        if key in JOBS and JOBS[key].poll() is None:
            raise RuntimeError("Launch is already supervised: " + key)
        process = subprocess.Popen(
            _launch_args(distro, {"op": "launch", "argv": argv}),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf-8",
            errors="replace",
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        JOBS[key] = process
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            return {"job": key, "state": "starting", "argv": argv}
        raise RuntimeError("Launch exited: " + process.stdout.read()[-1500:])


def _finish_jobs():
    with JOBS_LOCK:
        for process in JOBS.values():
            if process.stdin and not process.stdin.closed:
                process.stdin.close()


atexit.register(_finish_jobs)


def register(server):
    @server.tool()
    def ros_catalog(distro: Distro) -> dict:
        """List pinned PiPER launch files, arguments, message/service definitions and ROS driver environment."""
        telemetry = dict(FEEDBACK)
        if distro == "foxy":
            telemetry = {
                k: v
                for k, v in telemetry.items()
                if k in {"end_pose", "arm_status", "joint_states_single"}
            }
            telemetry["end_pose"] = "geometry_msgs/Pose"
        return {
            **CATALOG[distro],
            "upstream_commit": (
                "ac41fcbcdda598f01b51cf6175ed9a24d0dacadc"
                if distro == "noetic"
                else "02c65bb66a2a3f0b1638f0c166659f0468e1fc6e"
            ),
            "telemetry": telemetry,
            "joint_command_topic": _joint_topic(distro),
            "services": SERVICES if distro == "noetic" else {"enable_srv": SERVICES["enable_srv"]},
            "parameters": sorted(PARAMS if distro == "noetic" else PARAMS - {"gripper_val_mutiple"}),
            "workspace_configured": bool(_cfg(distro, "SETUP")),
            "wsl_distro": _cfg(distro, "WSL_DISTRO") or None,
            "namespace": _name(distro, "").rstrip("/") or "/",
        }

    @server.tool()
    def ros_graph(distro: Distro) -> dict:
        """Discover running topics, services and their participants in the configured ROS graph."""
        return _call(distro, "graph")

    @server.tool()
    def ros_feedback(
        distro: Distro,
        topic: Literal[
            "joint_states_single", "arm_status", "end_pose", "end_pose_euler", "mujoco_joint_states_pub"
        ],
        timeout: Timeout = 5,
    ) -> dict:
        """Wait for one fresh typed telemetry message, including ROS1 stamped pose / ROS2 unstamped pose."""
        if distro == "foxy" and topic in {"end_pose_euler", "mujoco_joint_states_pub"}:
            raise ValueError("No such feedback in Foxy")
        typ = "geometry_msgs/Pose" if distro == "foxy" and topic == "end_pose" else FEEDBACK[topic]
        return _call(
            distro,
            "read",
            name="/" + topic if topic.startswith("mujoco_") else _name(distro, topic),
            type=typ,
            timeout=timeout,
        )

    @server.tool()
    def ros_command_joints(
        distro: Distro,
        radians: Vector,
        speed_percent: Percent,
        gripper_input_m: Width | None = None,
        gripper_effort: Effort = 1,
    ) -> dict:
        """Publish one six-axis target, angles in radians. Foxy requires explicit gripper input to prevent implicit closure. Driver may multiply gripper input under RViz."""
        _joints(radians)
        if distro == "foxy" and gripper_input_m is None:
            raise ValueError("Provide explicit gripper input; Foxy otherwise commands closure")
        positions = list(radians)
        if gripper_input_m is not None:
            positions.append(gripper_input_m)
        return _publish(
            distro,
            _joint_topic(distro),
            "sensor_msgs/JointState",
            {
                "name": ["joint" + str(i + 1) for i in range(len(positions))],
                "position": positions,
                "velocity": [0.0] * 6 + [float(speed_percent)],
                "effort": [0.0] * 6 + [float(gripper_effort)],
            },
        )

    @server.tool()
    def ros_command_pose(
        distro: Distro,
        xyz_m_rpy_rad: Vector,
        gripper_m: Width,
        target: Literal["pos_cmd", "pin_pos_cmd"] = "pos_cmd",
        mode1: int = 0,
        mode2: int = 0,
    ) -> dict:
        """One pose in metres/radians. Both direct drivers fix speed at 50%. Pinocchio publishes joint targets at driver default speed with gripper closed."""
        _finite(xyz_m_rpy_rad)
        if target == "pin_pos_cmd" and distro != "noetic":
            raise ValueError("pin_pos_cmd is Noetic only")
        if target == "pin_pos_cmd" and gripper_m != 0:
            raise ValueError(
                "The upstream Pinocchio node commands zero gripper width on every accepted target"
            )
        data = dict(zip(("x", "y", "z", "roll", "pitch", "yaw"), xyz_m_rpy_rad))
        return _publish(
            distro,
            _name(distro, target),
            "piper_msgs/PosCmd",
            dict(data, gripper=gripper_m, mode1=mode1, mode2=mode2),
        )

    @server.tool()
    def ros_enable(
        distro: Distro, enabled: bool, transport: Literal["service", "topic"] = "service"
    ) -> dict:
        """Enable/disable motors. The upstream driver may also actuate the gripper."""
        if transport == "service":
            return _service(distro, "enable_srv", {"enable_request": enabled})
        return _publish(distro, _name(distro, "enable_flag"), "std_msgs/Bool", {"data": enabled})

    @server.tool()
    def ros_stop_or_reset(operation: Literal["stop", "reset"]) -> dict:
        """Call the Noetic stop_srv or reset_srv once. Stop may release holding torque. Reset clears the stop."""
        return _service("noetic", operation + "_srv", {})

    @server.tool()
    def ros_block_arm(block: bool) -> dict:
        """Noetic block_arm gates the driver's joint/pose subscribers."""
        return _service("noetic", "block_arm", {"data": block})

    @server.tool()
    def ros_go_zero(is_mit_mode: bool = False) -> dict:
        """Command all joints to zero using the Noetic driver's fixed 50% speed; can cause major motion."""
        return _service("noetic", "go_zero_srv", {"is_mit_mode": is_mit_mode})

    @server.tool()
    def ros_gripper(
        width_m: Width,
        effort: Annotated[float, Field(ge=0.5, le=2)],
        gripper_code: Literal[0, 1, 2, 3],
        set_current_as_zero: bool = False,
    ) -> dict:
        """Noetic gripper_srv. Codes 0/1 disable/enable, 2/3 also clear errors. Zero flag changes calibration."""
        return _service(
            "noetic",
            "gripper_srv",
            {
                "gripper_angle": width_m,
                "gripper_effort": effort,
                "gripper_code": gripper_code,
                "set_zero": 174 if set_current_as_zero else 0,
            },
        )

    @server.tool()
    def ros_moveit(
        operation: Literal["arm", "gripper", "piper", "endpose"],
        max_velocity: Scale,
        max_acceleration: Scale,
        radians: Vector | None = None,
        gripper_m: Width | None = None,
        xyz_m_quaternion_xyzw: Annotated[list[float], Field(min_length=7, max_length=7)] | None = None,
    ) -> dict:
        """Noetic moveit_ctrl services. Driver may return success despite planner failure; verify telemetry. The gripper handler does not apply speed/acceleration scaling."""
        if operation in {"arm", "piper"}:
            if radians is None:
                raise ValueError("Missing six commanded joints")
            _joints(radians)
        if operation in {"gripper", "piper"} and gripper_m is None:
            raise ValueError("Missing gripper width")
        if operation == "endpose":
            if xyz_m_quaternion_xyzw is None:
                raise ValueError("Expected xyz and quaternion xyzw")
            _finite(xyz_m_quaternion_xyzw)
            if abs(math.hypot(*xyz_m_quaternion_xyzw[3:]) - 1) > 0.001:
                raise ValueError("Quaternion must be unit length")
        data = {
            "joint_states": radians or [0.0] * 6,
            "gripper": gripper_m or 0.0,
            "joint_endpose": xyz_m_quaternion_xyzw or [0.0] * 6 + [1.0],
            "max_velocity": max_velocity,
            "max_acceleration": max_acceleration,
        }
        return _service(
            "noetic",
            "joint_moveit_ctrl_" + operation,
            data,
            typ="moveit_ctrl/JointMoveitCtrl",
            timeout=60,
        )

    @server.tool()
    def ros_sim_joint(
        simulator: Literal["mujoco", "gazebo"], joint: Annotated[int, Field(ge=1, le=8)], value: float
    ) -> dict:
        """Send one joint target to a Noetic simulation-specific topic. Joint 1–6 radians, gripper joints metres."""
        _finite([value])
        name = "joint" + str(joint)
        if simulator == "mujoco":
            return _publish(
                "noetic",
                "/mujoco_joint_states_ctrl",
                "sensor_msgs/JointState",
                {"name": [name], "position": [value]},
            )
        return _publish(
            "noetic",
            "/gazebo/" + name + "_position_controller/command",
            "std_msgs/Float64",
            {"data": value},
        )

    @server.tool()
    def ros_driver_parameter(
        distro: Distro, name: str, value: str | bool | float | None = None
    ) -> dict:
        """Read a driver parameter, or store a supplied value. Driver consumes most parameters at node construction."""
        if name not in PARAMS or (name == "gripper_val_mutiple" and distro == "foxy"):
            raise ValueError("Parameter is unavailable for this driver")
        node = _name(distro, "piper_ctrl_single_node")
        if value is not None:
            if name == "can_port":
                if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,14}", value):
                    raise ValueError("Invalid CAN interface")
            elif name == "gripper_val_mutiple":
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError("Use a finite positive driver multiplier")
            elif type(value) is not bool:
                raise ValueError("Expected boolean")
        if distro == "noetic":
            return _call(
                distro,
                "param_get" if value is None else "param_set",
                name=node + "/" + name,
                value=value,
            )
        argv = ["ros2", "param", "get" if value is None else "set", node, name]
        if value is not None:
            argv.append(str(value).lower() if isinstance(value, bool) else str(value))
        return _call(distro, "param_cli", argv=argv)

    @server.tool()
    def ros_launch(distro: Distro, entry: str, arguments: dict[str, str] | None = None) -> dict:
        """Start an allowlisted upstream launch file in the configured workspace. auto_enable defaults to false. RViz and MoveIt can publish joint targets to a shared graph."""
        require_owner("ros")
        argv = _launch_command(distro, entry, arguments or {})
        if _cfg(distro, "NAMESPACE").strip("/"):
            raise ValueError(
                "Official launch files run in the root namespace. Start a namespaced driver separately or use ros_run_driver."
            )
        return _start_job(distro, entry, argv)

    @server.tool()
    def ros_run_driver(
        distro: Distro,
        can_port: str = "can0",
        auto_enable: bool = False,
        gripper_exist: bool = True,
        rviz_ctrl_flag: bool = False,
        gripper_val_mutiple: float = 1.0,
    ) -> dict:
        """Run the control node directly with explicit, correctly spelled driver parameters (including Foxy gripper_exist). Connects to CAN."""
        require_owner("ros")
        if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,14}", can_port):
            raise ValueError("Invalid CAN interface")
        if not math.isfinite(gripper_val_mutiple) or gripper_val_mutiple <= 0:
            raise ValueError("Use a finite positive gripper multiplier")
        if distro == "foxy" and gripper_val_mutiple != 1.0:
            raise ValueError("This multiplier is Noetic only")
        params = {
            "can_port": can_port,
            "auto_enable": str(auto_enable).lower(),
            "gripper_exist": str(gripper_exist).lower(),
            "rviz_ctrl_flag": str(rviz_ctrl_flag).lower(),
        }
        node_name = "piper_ctrl_single_node"
        if distro == "noetic":
            params["gripper_val_mutiple"] = str(gripper_val_mutiple)
            argv = [
                "rosrun",
                "piper",
                "piper_ctrl_single_node.py",
                "__name:=" + node_name,
                "__ns:=" + (_name(distro, "").rstrip("/") or "/"),
            ]
            argv.extend("_" + key + ":=" + val for key, val in params.items())
            argv.append("joint_ctrl_single:=" + _joint_topic(distro))
        else:
            argv = [
                "ros2",
                "run",
                "piper",
                "piper_single_ctrl",
                "--ros-args",
                "-r",
                "__node:=" + node_name,
                "-r",
                "__ns:=" + (_name(distro, "").rstrip("/") or "/"),
                "-r",
                "joint_ctrl_single:=" + _joint_topic(distro),
            ]
            for key, val in params.items():
                argv.extend(["-p", key + ":=" + val])
        return _start_job(distro, "piper/direct_driver", argv)

    @server.tool()
    def ros_run_moveit_service_node() -> dict:
        """Start the Noetic moveit_ctrl service provider inside the prepared MoveIt graph."""
        require_owner("ros")
        return _start_job(
            "noetic",
            "moveit_ctrl/server",
            [
                "rosrun",
                "moveit_ctrl",
                "joint_moveit_ctrl_server.py",
                "__ns:=" + (_name("noetic", "").rstrip("/") or "/"),
            ],
        )

    @server.tool()
    def ros_run_pinocchio() -> dict:
        """Start the Noetic Pinocchio IK node; accepted targets produce seven joint commands with gripper set to zero."""
        require_owner("ros")
        # Use the upstream ROS node directly. Its standalone keyboard loop requires a terminal.
        entrypoint = (
            "from pathlib import Path; import sys, runpy, rospkg, rospy;"
            "p=Path(rospkg.RosPack().get_path('piper'))/'scripts/piper_pinocchio/piper_pinocchio.py';"
            "sys.path.insert(0,str(p.parent)); module=runpy.run_path(str(p));"
            "node=module['C_PiperIK'](); rospy.spin()"
        )
        return _start_job(
            "noetic",
            "piper_ik/pinocchio",
            [
                "python3",
                "-c",
                entrypoint,
                "__ns:=" + (_name("noetic", "").rstrip("/") or "/"),
                "/joint_states:=" + _joint_topic("noetic"),
            ],
        )

    @server.tool()
    def ros_launch_jobs() -> dict:
        """List only launches supervised by this MCP instance. Use ros_graph to verify node registration."""
        with JOBS_LOCK:
            return {
                key: {"running": proc.poll() is None, "exit_code": proc.returncode}
                for key, proc in JOBS.items()
            }

    @server.tool()
    def ros_stop_launch(job: str) -> dict:
        """Terminate a launch owned by this MCP instance. This stops software processes and does not confirm a hardware stop."""
        require_owner("ros")
        with JOBS_LOCK:
            if job not in JOBS:
                raise ValueError("Unknown launch job")
            proc = JOBS[job]
            if not proc.stdin.closed:
                proc.stdin.close()
            proc.wait(timeout=12)
            output = proc.stdout.read()[-2400:]
            del JOBS[job]
            return {"job": job, "exit_code": proc.returncode, "output": output}
