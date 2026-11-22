"""Direct, named PiPER operations. Previews are constructed without opening a device."""

from __future__ import annotations

import os
from time import monotonic
from typing import Annotated, Literal

from pydantic import Field

from control_owner import owner
from sdk_backend import Protocol, settings
from sdk_motion import AXES, Speed, arm_feedback, value_of

Teach = Literal["record", "end_record", "play", "pause", "resume", "terminate", "go_to_start"]
Track = Literal[
    "pause",
    "resume",
    "clear_current",
    "clear_all",
    "query_current",
    "terminate",
    "begin_transfer",
    "end_transfer",
]
TEACH = {
    "record": 1,
    "end_record": 2,
    "play": 3,
    "pause": 4,
    "resume": 5,
    "terminate": 6,
    "go_to_start": 7,
}
TRACK = {
    "pause": 1,
    "resume": 2,
    "clear_current": 3,
    "clear_all": 4,
    "query_current": 5,
    "terminate": 6,
    "begin_transfer": 7,
    "end_transfer": 8,
}
AXIS = Literal["X", "Y", "Z", "RX", "RY", "RZ"]
Scalar = Annotated[float, Field(allow_inf_nan=False)]
GROUPS = [
    (
        "连接 读取 反馈 状态",
        [
            "backend_status",
            "sdk_configure_connection",
            "sdk_open",
            "read_state",
            "sdk_read",
            "sdk_close",
        ],
        "CAN 设备与实时反馈",
    ),
    (
        "关节 点动 +/- 相对转动 J1 J2 J3 J4 J5 J6 自转 回零",
        ["sdk_plan_joint_target", "sdk_plan_home", "sdk_apply_joint_target", "sdk_target_feedback"],
        "关节目标/增量，度；回零为六个绝对零角目标",
    ),
    (
        "点位 直线 位姿 姿态 平移 坐标点动 X Y Z RX RY RZ",
        ["sdk_move_pose", "sdk_offset_pose"],
        "MoveP/MoveL，mm 和度，速度百分比",
    ),
    ("圆弧 三点 圆弧运动", ["sdk_move_arc"], "MoveC，起点、途经点、终点"),
    (
        "抓取 夹爪 开合 宽度 力矩",
        ["sdk_gripper", "sdk_catalog", "sdk_call"],
        "开口用 mm，力矩用 N·m；V3 附件支持角度控制",
    ),
    (
        "使能 失能 急停 停下 恢复",
        ["sdk_drive", "request_software_stop", "sdk_call"],
        "按电机使能，软件停止，厂家恢复指令",
    ),
    ("示教 拖动 录制 回放 暂停 恢复 终止 起点", ["sdk_teaching"], "控制器内示教轨迹"),
    ("轨迹库 图形 画图 绘图 多点 重复 播放", [], "本地主机保存的路径，按已核对的关节/点位/直线点发送"),
    ("规划 轨迹传输 清除", ["sdk_trajectory_control"], "厂家的轨迹控制字；文件格式和上传流程依固件"),
    ("主从 联动 示教臂 输出臂", ["sdk_linkage"], "主从角色和 CAN 标识符偏移"),
    (
        "速度 百分比 MIT CPV 载荷 电机 碰撞保护 标定 设零",
        ["set_speed", "sdk_catalog", "sdk_call"],
        "根据固件查询 MotionCtrl_2、JointMitCtrl、JointConfig 等方法",
    ),
    (
        "ROS MoveIt Pinocchio 仿真",
        [
            "ros_catalog",
            "ros_plan_joint_target",
            "ros_apply_joint_target",
            "ros_target_feedback",
            "ros_moveit",
        ],
        "操作所选工作区的厂家 ROS 驱动",
    ),
]


def register(server, session):
    ops = server.operations

    @server.tool()
    def sdk_configure_connection(
        protocol: Protocol,
        bus: Literal["agx_cando", "pcan", "socketcan", "gs_usb", "slcan", "virtual"],
        channel: Annotated[str, Field(min_length=1, max_length=256)],
        allow_device_writes: bool = False,
    ) -> dict:
        """Select the adapter, firmware protocol and write setting in this running MCP process. Requires a closed SDK connection. Does not open any adapter, enable motors or transmit. Windows manufacturer adapter uses agx_cando and a device index such as '0'."""
        if channel != channel.strip() or not channel.isprintable():
            raise ValueError(
                "Supply a printable adapter/channel identifier without surrounding whitespace."
            )
        if bus == "agx_cando" and not (channel.isascii() and channel.isdecimal()):
            raise ValueError("The Windows manufacturer adapter uses a decimal device index.")
        with session.lock:
            if session.pipe is not None:
                raise RuntimeError(
                    "Close the existing SDK session before selecting a different connection or write setting."
                )
            if bus != "virtual" and owner() != "sdk":
                raise RuntimeError(
                    "The SDK must be the selected control backend for a physical CAN adapter."
                )
            changed = {
                "ARMROBOT_SDK_PROTOCOL": protocol,
                "ARMROBOT_SDK_CHANNEL": channel,
                "ARMROBOT_SDK_BUS": bus,
                "ARMROBOT_SDK_WRITES": "1" if allow_device_writes else "0",
            }
            saved = {k: os.environ.get(k) for k in changed}
            os.environ.update(changed)
            try:
                protocol, channel, bus = settings()
            except Exception:
                for key, value in saved.items():
                    if value is None:
                        os.environ.pop(key, None)
                    else:
                        os.environ[key] = value
                raise
            return {
                "protocol": protocol,
                "channel": channel,
                "bus": bus,
                "writes_enabled": allow_device_writes,
                "connection_open": False,
                "scope": "this MCP process until restart",
            }

    @server.tool()
    def arm_actions(search: str = "") -> list[dict]:
        """按中文动作、轴名或工具名查找 PiPER 自然语言指令的直接调用入口。空查询列出全部动作组。"""
        results = []
        for terms, names, detail in GROUPS:
            if not names:
                names = [name for name in ops if name.startswith(("path_", "trajectory_"))]
            if all(
                word.casefold() in " ".join([terms, detail, *names]).casefold()
                for word in search.split()
            ):
                results.append({"actions": terms, "tools": names, "description": detail})
        return results

    @server.tool()
    def read_state() -> dict:
        """Read direct SDK status, six joint angles, Cartesian position, orientation and gripper feedback. Units are degrees and mm. Unreceived groups are returned as absent."""
        with session.lock:
            status = session.call("GetArmStatus", {})
            joints = session.call("GetArmJointMsgs", {})
            pose = session.call("GetArmEndPoseMsgs", {})
            gripper = session.call("GetArmGripperMsgs", {})
        now = monotonic()

        def axes(packet, values, fields):
            ticks = packet["axis_group_monotonic"]
            ages = [None if tick is None else now - tick for tick in ticks]
            return {
                "values": [
                    None if ticks[i // 2] is None else values[k] / 1000 for i, k in enumerate(fields)
                ],
                "age_seconds_per_pair": ages,
                "fresh": all(age is not None and 0 <= age <= 1 for age in ages),
            }

        return {
            "source": "sdk",
            "status": status["result"] if status.get("age_seconds") is not None else None,
            "status_age_seconds": status.get("age_seconds"),
            "joints_deg": axes(joints, joints["measured_mdeg"], [f"J{i}" for i in range(1, 7)]),
            "pose_mm_deg": axes(pose, pose["result"]["end_pose"], [f"{a}_axis" for a in AXES]),
            "gripper_native": gripper["result"] if gripper["result"].get("time_stamp") else None,
        }

    @server.tool()
    def sdk_drive(
        enabled: bool, joint: Literal["all", 1, 2, 3, 4, 5, 6] = "all", execute: bool = False
    ) -> dict:
        """Enable or disable all drives or a specific joint via CAN. Returns controller dispatch receipt. Disabling a loaded joint can release holding torque."""
        return ops["sdk_call"](
            "EnableArm" if enabled else "DisableArm",
            {"motor_num": 7 if joint == "all" else joint},
            execute,
        )

    @server.tool()
    def sdk_plan_home(speed_percent: Speed) -> dict:
        """Prepare a MoveJ to six absolute encoder-zero angles at the requested speed. Physical home motion is submitted separately with sdk_apply_joint_target."""
        return ops["sdk_plan_joint_target"](
            {f"J{i}": 0 for i in range(1, 7)}, speed_percent=speed_percent
        )

    @server.tool()
    def set_speed(percent: Speed, execute: bool = False) -> dict:
        """Set the controller speed percentage while retaining its fresh CAN position-motion mode (MoveP/J/L/C). Returns the native command preview by default."""
        with session.lock:
            _, status = arm_feedback(session)
            mode = value_of(status["mode_feed"])
            if value_of(status["ctrl_mode"]) != 1 or mode not in (0, 1, 2, 3):
                raise RuntimeError(
                    "Current device feedback must select CAN MoveP, MoveJ, MoveL or MoveC."
                )
            return ops["sdk_call"](
                "MotionCtrl_2",
                {"ctrl_mode": 1, "move_mode": mode, "move_spd_rate_ctrl": percent},
                execute,
            )

    @server.tool()
    def request_software_stop(ros_distro: Literal["noetic", "foxy"] | None = None) -> dict:
        """Send a software stop to the selected native backend. SDK sends EmergencyStop(1). Noetic uses stop_srv. Foxy has no dedicated stop service."""
        if owner() == "ros":
            if ros_distro != "noetic":
                raise ValueError(
                    "Select noetic for the Noetic stop service. Foxy exposes no separate stop service."
                )
            return ops["ros_stop_or_reset"]("stop")
        return ops["sdk_call"]("EmergencyStop", {"emergency_stop": 1}, True)

    @server.tool()
    def sdk_teaching(action: Teach, execute: bool = False) -> dict:
        """Use the firmware drag-teaching controls: start/end a recording, replay, pause, resume, terminate, or move to the recorded start."""
        return ops["sdk_call"]("MotionCtrl_1", {"grag_teach_ctrl": TEACH[action]}, execute)

    @server.tool()
    def sdk_trajectory_control(action: Track, execute: bool = False) -> dict:
        """Send a named native track-control request. begin/end transfer are protocol control flags. A dispatch receipt does not confirm upload of any file."""
        return ops["sdk_call"]("MotionCtrl_1", {"track_ctrl": TRACK[action]}, execute)

    @server.tool()
    def sdk_linkage(
        role: Literal["teach_input", "motion_output"],
        feedback_offset: Literal[0, 16, 32],
        control_offset: Literal[0, 16, 32],
        linkage_offset: Literal[0, 16, 32],
        execute: bool = False,
    ) -> dict:
        """Configure one arm's native master/slave role and the three explicitly chosen CAN offsets. A linkage pair requires correct physical wiring and roles on each device."""
        return ops["sdk_call"](
            "MasterSlaveConfig",
            {
                "linkage_config": 250 if role == "teach_input" else 252,
                "feedback_offset": feedback_offset,
                "ctrl_offset": control_offset,
                "linkage_offset": linkage_offset,
            },
            execute,
        )

    @server.tool()
    def sdk_offset_pose(
        delta: dict[AXIS, Scalar],
        mode: Literal["point", "linear"],
        speed_percent: Speed,
        execute: bool = False,
    ) -> dict:
        """Move relative to fresh reported coordinates. XYZ offsets are mm and RX/RY/RZ are component-wise Euler degrees in the displayed base frame. For flange spin use a relative J6 target."""
        if not delta or not set(delta).issubset(AXES) or not any(delta.values()):
            raise ValueError("Supply a nonzero offset on at least one valid axis.")
        with session.lock:
            _, status = arm_feedback(session)
            if value_of(status["motion_status"]) != 0:
                raise RuntimeError("Relative moves require a stationary starting position.")
            sample = session.call("GetArmEndPoseMsgs", {})
            ticks = sample["axis_group_monotonic"]
            now = monotonic()
            if len(ticks) != 3 or any(t is None or not 0 <= now - t <= 1 for t in ticks):
                raise RuntimeError("All three pairs of pose feedback must be fresh.")
            current = sample["result"]["end_pose"]
            start = [current[f"{axis}_axis"] / 1000 for axis in AXES]
            target = [x + delta.get(axis, 0) for axis, x in zip(AXES, start)]
            result = ops["sdk_move_pose"](target, mode, speed_percent, execute=execute)
            return {"start_mm_deg": start, "target_mm_deg": target, **result}
