# SDK 末端、圆弧与夹爪

这三个工具通过已打开的同一条 `sdk_open` 连接发送厂家控制指令。每次默认返回预览。指定 `execute=true` 后，工具读取控制器反馈，再按预览的顺序提交。现场安装及写入设置见 [SDK 指南](SDK.md)。

| 工具 | 参数及单位 | 动作 |
| --- | --- | --- |
| `sdk_move_pose` | `pose_mm_deg` 依次为 X、Y、Z（毫米）、RX、RY、RZ（度），`mode` 取 `point` 或 `linear`，`speed_percent` 为整数 1–100 | 绝对末端点位或直线运动。保持已有夹爪指令。 |
| `sdk_move_arc` | `start_mm_deg`、`via_mm_deg`、`end_mm_deg` 各为相同格式的六维绝对位姿，另给 `speed_percent` | 按 MoveC 顺序发送起点、途经点、终点和相应标记。三个位置量化后必须互异且不共线。 |
| `sdk_gripper` | `width_mm` 为目标开度，`torque_nm` 为力矩 0–5 N·m | 使用宽度模式发送一条夹爪使能及目标指令。执行时按现场 SDK 配置的夹爪行程校验开度，保留现有零点。 |

例如，调用 `sdk_gripper(width_mm=33, torque_nm=0.75)` 会预览厂家参数 `gripper_angle=33000`、`gripper_effort=750`。末端坐标和转角以 0.001 mm 和 0.001° 为单位取整。配置了 `ARMROBOT_SDK_CARTESIAN_LIMITS` 时，所有点都在首次发帧前按六轴界限检查。轴向范围校验无法判断笛卡尔路径是否存在逆解或沿途有无障碍。

末端工具先读取六台驱动及机械臂状态，确认使能、无故障并且上一目标已到位，然后设置模式和速度。收到后续反馈并验证目标模式后，才发送末端位姿。返回的 `frames_sent` 是已提交的 CAN 帧数；判断实际到位需核对 `GetArmStatus` 和 `GetArmEndPoseMsgs`。夹爪可查看 `GetArmGripperMsgs`。若序列中断，`completed` 列出成功提交的步骤，`failed_step`、`phase`、`failed_step_delivery` 和 `error` 说明中断位置和已知情况。工具不会自动重发。

离线验证使用厂家 SDK 及内存虚拟 CAN 总线。点位、直线、圆弧和夹爪分别捕获到 4、4、14 和 1 帧，并核对标识及顺序。夹爪报文的开度和力矩字段也按字节比对。实际机械臂的运动轨迹和夹爪动作待现场确认。[厂家 MoveC 示例](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/demo/V2/piper_ctrl_moveC.py) · [厂家 SDK 方法及单位](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/interface/piper_interface_v2.py)
