# PiPER 机械臂 MCP

用中文告诉 Codex 想让机械臂做什么。Codex 选择对应的脚本工具，由厂家 SDK 通过 CAN 直接向 PiPER 发指令，也可以通过已配置的 ROS 驱动发送。运行环境与 ArmRobotUA 桌面窗口相互独立。MCP 启动时只注册工具。

## 自然语言操作

| 对 Codex 说 | 脚本如何处理 |
| --- | --- |
| “读六个关节现在的角度” | `read_state` 从 SDK 读反馈，各组附采样年龄。尚未收到的值显示为空。 |
| “先看 J3 加 45°、速度 5% 的目标” | `sdk_plan_joint_target` 读取三组关节反馈，保留另外五轴，核对 SDK 及设备限位，返回六轴目标和一次性编号。 |
| “按刚才的目标转一次，看是否到位” | `sdk_apply_joint_target` 核对起点、模式和速度指令，发送 MoveJ；`sdk_target_feedback` 比较发送后的实测角度。 |
| “末端在基坐标系沿 X 正向移动 10 mm，走直线” | `sdk_offset_pose` 从新鲜末端反馈计算绝对目标；直线用 MoveL，点位用 MoveP；速度和执行意图从当前请求确定。 |
| “末端像拧旋钮一样自转四分之一圈” | 对 J6 准备 ±90° 的相对关节目标。用户指定的方向、速度及实测行程决定是否可执行。 |
| “末端沿这三个位置走圆弧” | `sdk_move_arc` 检查三个位置，按厂家顺序装入起点、途经点和终点。 |
| “夹爪开到 30 mm，力矩 0.75 N·m” | `sdk_gripper` 把工程单位转换成所选协议的数值并生成指令。 |
| “录制拖动示教，然后回放” | `sdk_teaching` 分别调用控制器的记录、结束和回放操作，可暂停、恢复、终止或返回起点。 |
| “保存这些点，沿轨迹走一遍” | 轨迹库保存有序目标。Codex 按点推进，上一个目标的反馈达到要求才提交下一个。多点直线可组成画线轨迹。[轨迹库说明](PATHS.md) |
| “查这个固件的 MIT、电机标定或主从指令” | `arm_actions` 按动作查入口。`sdk_catalog` 按协议列出方法、参数及官方源码，`sdk_call` 可预览并执行已识别的方法。 |
| “停止” | `request_software_stop` 通过 SDK 发送软件急停或使用指定的 Noetic 停止服务。现场紧急情况使用实体急停。 |

## 与桌面软件动作的对应

下表依据用户提供的 ArmRobotUA.exe（SHA-256 为 `502462511EE2A4D0D690B700F850E72F8370FF3304360FBB88BCBCEF64CF5108`）中可识别的运动模式和控件，与厂家接口逐项对照。SDK/ROS 接收控制参数，动作在控制器上执行。[逐动作命令、CAN 帧和反馈对照](ACTIONS.md)

| 上位机功能 | 直接接口及边界 |
| --- | --- |
| J1–J6 的加减、定角、速度、六轴回零 | 单轴/多轴绝对或相对 MoveJ；回到已建立的关节零位可用六个零角目标。编码器零点标定使用另一个厂家指令 JointConfig。 |
| XYZ、Rx/Ry/Rz、点位、直线、圆弧运动 | MoveP、MoveL、MoveC；目标及速度见 [SDK 运动工具](SDK_MOTION.md)。RX/RY/RZ 增量按反馈欧拉角分量计算。 |
| 所有电机或单个电机使能、失能、停止、恢复 | EnableArm、DisableArm、EmergencyStop 等。发帧结果与设备反馈分别返回。 |
| 夹爪开合、力矩、清错、设零 | GripperCtrl，V3 有额外的角度控制及状态反馈；实际功能随末端附件和固件而异。 |
| 拖动示教、记录回放、暂停、继续、移动到起点、终止 | MotionCtrl_1 示教指令；SDK 也提供轨迹控制、角色与通道设置。 |
| 主从随动 | MasterSlaveConfig 配置相应角色与报文偏移，每个控制器按实际接线配置；双臂同步还需要现场硬件。 |
| 多点与画线 | 脚本可以按关节或末端目标复现路径。绘图需要把图形转换为工作平面上的实际坐标、姿态和进退刀点。终端私有轨迹文件及由固件保存的程序有独立的格式和握手。 |
| 运行参数 | 电机角度/速度/加速度、末端速度/加速度、负载、碰撞防护、主从模式和固件版本查询等均按协议目录提供。 |
| 主机环境 | Linux SocketCAN 的列举、配置和虚拟接口。正运动学与姿态换算可离线调用。 |

上位机的灯光、固件刷写、窗口视角和文件编辑属于运动以外的功能。公开 SDK 给出了灯光帧标识，所核对版本的灯光发送实现为空。刷写和上位机私有轨迹包的完整写入协议也没有随这些接口提供。轨迹库表述的是脚本自己的文件与执行流程；厂家文件互导和控制器端私有包上传需要相应的格式说明或可核对的样本。

## 配置与更新

本机的 `armrobot` 服务已使用专用 Python 环境。重启 Codex 后可在新聊天中说“调用 armrobot 检查后端”。`backend_status` 会显示实际 Python、SDK 版本、所选通道、协议和写入开关。

- **SDK** 默认为 `ARMROBOT_CONTROL_BACKEND=sdk`。可直接告诉 Codex 实际适配器、通道和协议，由 `sdk_configure_connection` 在本次会话内完成选择，再调用 `sdk_open`。也可在服务环境中持久配置。Windows 已接入松灵的 `agx_cando`，Linux 默认使用 `socketcan`。[SDK 配置与协议](SDK.md)
- **ROS** 设为 `ARMROBOT_CONTROL_BACKEND=ros`。Noetic 和 Foxy 各按其原生消息和服务工作，Windows 可调用 WSL 中的相应 Linux 工作区。Foxy 驱动的服务少于 Noetic，部分动作需要使用 SDK。[ROS 配置与分支差异](ROS.md)
- **离线** 可使用 `ARMROBOT_CONTROL_BACKEND=none` 检查目录、参数编码、运动学及轨迹。虚拟 CAN 使用独立虚拟通道。现场实验还要确认适配器、固件、设备限位以及实际到位反馈。
- **其他主机安装** 请在项目目录用 Python 3.10 或更新版本运行以下示例。公开接口清单固定到下列上游版本。

```powershell
python -m venv .venv
$armPython = (Resolve-Path .venv/Scripts/python.exe).Path
& $armPython -m pip install -r requirements-sdk.txt
codex mcp add armrobot -- $armPython -B -X utf8 (Resolve-Path server.py).Path
codex mcp get armrobot
```

本机安装目录是开发仓库的 Git 克隆，不会自动更新。以后从本地开发仓库更新可运行以下命令，再重启 Codex。

```powershell
git -C "$env:USERPROFILE/.codex/tools/armrobot-mcp" pull --ff-only
```

## 版本与复核

厂家 SDK 为 0.7.0a1。Legacy 和 V2 各列出 71 个接口目录项，V3 列出 77 个，两代 ROS 驱动共索引 42 个 PiPER 启动文件。SDK 中 `SetInstructionResponse` 已废弃，执行会明确返回相应信息。查阅时可使用固定版本的 [SDK 源码](https://github.com/agilexrobotics/piper_sdk/tree/b847e5393a7ce6ff8508d713eca7bdd3a42421b4)、[ROS 1 Noetic](https://github.com/agilexrobotics/Piper_ros/tree/ac41fcbcdda598f01b51cf6175ed9a24d0dacadc) 和 [ROS 2 Foxy](https://github.com/agilexrobotics/Piper_ros/tree/02c65bb66a2a3f0b1638f0c166659f0468e1fc6e)。

离线验证可运行 `python -B -m unittest discover -s tests`。厂商 SDK 虚拟 CAN 协议和关节闭环回归可分别运行 `python -B tests/check_sdk_offline.py`、`python -B tests/check_sdk_targets.py`。这些测试使用虚拟总线或合成状态，不需要启动机械臂。
