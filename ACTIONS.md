# 桌面动作与 PiPER 指令对照

本表针对标准版六轴 PiPER，按桌面程序可识别的动作整理。报文 ID 用十六进制表示，为厂家协议的默认基址。执行时由官方库编码，参数含义与范围取决于协议和固件。主从模式可配置报文偏移。具体方法可用 `sdk_catalog(protocol, operation)` 查看。[V2 报文定义](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/piper_msgs/msg_v2/can_id.py) · [V3 报文定义](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/piper_msgs/msg_v3/can_id.py)

| 人要做的动作 | 厂家命令、反馈与 MCP 执行方式 |
| --- | --- |
| 改速度、选择运动方式 | `MotionCtrl_2` 在 `0x151` 携带控制方式、运动方式和速度百分比。高层动作自己指定速度；`set_speed` 也可基于当前点位/关节/直线/圆弧模式调速。 |
| 单关节 ±、转到某个角度、多轴协同 | MoveJ 的 `move_mode=1`。先从 `0x2A5–0x2A7` 读 J1–J6，然后 `JointCtrl` 用 `0x155–0x157` 发送六轴目标，各关节单位 0.001°。单轴增加角度时其他轴沿用实测值。 |
| 回零 | `sdk_plan_home` 将六轴目标设为已标定坐标系的 0°，沿用 MoveJ；提交前仍需核对实测起点与限位。设定编码器零点是独立配置操作。 |
| 指定点位、平移、改末端姿态 | MoveP 的 `move_mode=0`，MoveL 为 `2`。`EndPoseCtrl` 的 `0x152–0x154` 分别编码 X/Y、Z/RX、RY/RZ。XYZ 单位 0.001 mm，角度单位 0.001°。坐标点动按新鲜 `0x2A2–0x2A4` 反馈加增量。 |
| 走一段圆弧 | MoveC 的 `move_mode=3`。依次发三个末端目标，各用 `MoveCAxisUpdateCtrl` 的 `0x158` 标为起点、途经点和终点，按厂家示例完成圆弧序列。[厂家 MoveC 示例](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/demo/V2/piper_ctrl_moveC.py) |
| 张开、夹紧、设力矩 | `GripperCtrl` 的 `0x159` 含开口、力矩和控制码，夹爪反馈来自 `0x2A8`。高层工具以 mm 和 N·m 接收数值。V3 支持的角度模式可查 `GripperCtrl_V3`。 |
| 使能/失能，软件停止或恢复 | `EnableArm/DisableArm` 通过 `0x471` 选择电机；`EmergencyStop` 使用 `0x150` 的急停字段。上位控制器的模式、运行状态、故障和到位标志来自 `0x2A1`。 |
| 手拖记录与示教再现 | `MotionCtrl_1` 通过 `0x150` 的示教字段分别执行开始记录、结束记录、回放、暂停、继续、终止、到轨迹起点。`sdk_teaching` 将每种动作映射到对应控制码。 |
| 暂停及继续规划轨迹 | `sdk_trajectory_control` 使用 `0x150` 的轨迹字段，支持暂停、继续、清除、查询、终止、传输开始/结束。动作请求的回执和完整文件上传是不同层次的结果。 |
| 保存教点、按点回放、绘图 | `path_capture_point` 记录关节或末端反馈。`path_*` 使用本地保存的 J/P/L 目标，逐点执行并按新鲜反馈确认到位。工件平面图形可转换成一组带姿态的 MoveL 目标。 |
| 主从联动 | `MasterSlaveConfig` 通过 `0x470` 设置输入臂/输出臂角色和报文偏移。MCP 的功能是配置各臂，双臂的随动响应由实际接线、控制器与固件决定。 |
| 高级按电机控制 | `JointMitCtrl` 使用 `0x15A–0x15F`。版本不同，模式码和力矩编码不同，MCP 按选定协议校验。 |
| 行程、限速、末端参数及碰撞保护 | 查询/反馈/设置电机限位分别用 `0x472/0x473/0x474`；`JointConfig` 用 `0x475`；末端参数配置用 `0x479`，碰撞保护设置用 `0x47A`。这些设备设置会影响后续动作。 |

## 文件兼容性

桌面程序包含 `TraceFile (*.log)`、轨迹文件头和轨迹表字段。SDK 文档提到控制器上传时使用点索引、名称索引、应答与 CRC16；对应编码器实际仅编码三个控制字段，其余五个字节填零。两份开源 ROS 驱动也没有提供上位机私有文件的往返导入导出。当前版本使用独立的 JSON 轨迹库，通过关节与笛卡尔指令执行同一组物理目标。厂家文件布局、完整 CRC 规则和上传应答流程仍需对应版本的协议或样本。[轨迹消息定义](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/piper_msgs/msg_v2/transmit/arm_motion_ctrl_1.py) · [V2 编码器](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/protocol/protocol_v2/piper_protocol_v2.py)

## Windows 通讯

指定 EXE 含 `cando_open`、`cando_set_timing`、`cando_start` 和 `cando.dll`。对应 Windows 驱动为松灵的 `agx_cando`，可按数字索引选择适配器。本机安装的是 0.1.0；所连设备的索引和控制器固件协议留到现场确定。[厂家 Windows CAN 驱动](https://github.com/agilexrobotics/python-can-agx-cando/tree/fbd76e5c3e6b6d9b30eeb0610c5b595994d8ad94)
