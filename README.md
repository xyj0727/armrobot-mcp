# PiPER 机械臂 MCP

将松灵 AgileX PiPER 六轴机械臂接入 Codex。你可以用自然语言查看关节角度、预览运动目标、控制夹爪或逐点执行轨迹。服务通过 MCP（Model Context Protocol）向 Codex 提供带参数的工具，在本机通过官方 Python SDK 和 CAN 适配器，或通过已配置的 ROS 驱动，与机械臂通信。服务使用标准输入输出（stdio），可独立于 ArmRobotUA 桌面软件运行。

```mermaid
flowchart LR
    C["Codex 自然语言请求"] --> M["armrobot MCP"]
    M <-->|"命令与反馈"| S["松灵 Python SDK"]
    M <-->|"话题与服务"| R["ROS 驱动"]
    S <-->|"CAN 适配器"| P["PiPER 控制器"]
    R <-->|"CAN"| P
```

## 快速开始

准备 Git、Codex CLI 和 Python 3.10 或更新版本。首次安装可先跑虚拟 CAN，验证 Codex 能找到工具和读取返回值。以下命令在项目根目录执行。

**Windows PowerShell**

```powershell
git clone https://github.com/xyj0727/armrobot-mcp.git
Set-Location armrobot-mcp
python -m venv .venv
$armPython = (Resolve-Path .venv/Scripts/python.exe).Path
& $armPython -m pip install -r requirements-sdk.txt
codex mcp add --env ARMROBOT_CONTROL_BACKEND=none armrobot -- $armPython -B -X utf8 (Resolve-Path server.py).Path
codex mcp get armrobot
```

**Linux Bash**

```bash
git clone https://github.com/xyj0727/armrobot-mcp.git
cd armrobot-mcp
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-sdk.txt
codex mcp add --env ARMROBOT_CONTROL_BACKEND=none armrobot -- "$PWD/.venv/bin/python" -B -X utf8 "$PWD/server.py"
codex mcp get armrobot
```

重启 Codex 后，可以说“用 armrobot 检查后端，并列出 PiPER 的运动工具”。Codex 会调用 `backend_status` 和 `arm_actions`。如需试走完整的连接流程，可说“用 V2 的 virtual 通道 `piper-demo`，保持设备写入关闭，打开连接，读取状态，再关闭”。无模拟反馈源时，状态和角度显示为空，连接成功仅表示虚拟通道已打开。

Git 克隆不会自动更新。进入克隆目录运行 `git pull --ff-only`，有依赖变更时重新安装依赖，然后重启 Codex。

## 选择控制后端

| 后端 | 使用场景 | 配置 |
| --- | --- | --- |
| SDK/CAN | 直接读取状态、执行关节或末端运动、控制夹爪 | `ARMROBOT_CONTROL_BACKEND=sdk`。Windows 可使用松灵 `agx_cando`，通道为实际适配器索引。Linux 可使用已配置为 1 Mbit/s 的 SocketCAN，例如 `can0`。根据固件选择 `legacy`、`v2` 或 `v3`。 |
| ROS | 通过已有的 ROS 1 Noetic 或 ROS 2 Foxy 工作区使用话题和服务 | `ARMROBOT_CONTROL_BACKEND=ros`。配置对应工作区的 Linux `setup.bash` 路径。Windows 还需配置对应的 WSL 发行版。 |
| 离线 | 查询协议目录、预览支持的参数、计算正运动学、创建路径 | `ARMROBOT_CONTROL_BACKEND=none`。可额外打开进程内的 `virtual` 通道进行连接测试。 |

用 Codex 的 `--env` 参数或 MCP 环境配置选择后端。SDK 的适配器、通道、协议及设备写入开关可用 `sdk_configure_connection` 为当前进程配置，也可通过环境变量持久配置。实机首次接入时先关闭写入，打开连接并查看新鲜反馈。确认设备配置和运动空间后再启用设备写入。ROS 的服务和消息类型随驱动版本而异。[SDK 配置](SDK.md) · [ROS 配置](ROS.md)

## 工具与自然语言示例

| 常用任务 | 可对 Codex 说 | 主要工具 |
| --- | --- | --- |
| 状态检查 | “读取六个关节、末端位姿和夹爪反馈。” | `sdk_open`、`read_state`、`sdk_read` |
| 单关节相对运动 | “先预览 J3 正向转 10°，速度 5%，保持其他关节角度。” | `sdk_plan_joint_target`、`sdk_apply_joint_target`、`sdk_target_feedback` |
| 点位与直线运动 | “先预览末端沿基坐标系 X 正向移动 10 mm，走直线，速度 5%。” | `sdk_move_pose`、`sdk_offset_pose` |
| 三点圆弧 | “用我提供的三个绝对位姿预览圆弧路径。” | `sdk_move_arc` |
| 夹爪 | “预览夹爪开到 30 mm，力矩 0.75 N·m。” | `sdk_gripper` |
| 轨迹与绘图 | “记录当前位置为教点”“把这些 XY 笔画生成末端直线路径。” | `path_capture_point`、`path_save`、`path_preview`、`path_drawing` |
| 使能与停止 | “预览全部电机使能”“发送软件停止请求。” | `sdk_drive`、`request_software_stop` |
| 拖动示教与主从联动 | “查看示教录制、暂停和回放的操作”“查看主从配置参数。” | `sdk_teaching`、`sdk_trajectory_control`、`sdk_linkage` |
| 参数和诊断 | “列出 V2 的电机限位、碰撞保护和固件查询方法。” | `sdk_catalog`、`sdk_call` |
| ROS | “列出 Noetic 的话题和服务”“读取 Foxy 的关节反馈。” | `ros_catalog`、`ros_graph`、`ros_feedback`、`ros_plan_joint_target` |

### SDK 关节目标的调用过程

1. `sdk_plan_joint_target` 接受如下参数。它从实时反馈读取六轴角度，用当前值填充未指定的轴，并检查关节限位。预览可能发送限位查询。

   ```json
   {"values_deg":{"J3":10},"relative":true,"speed_percent":5}
   ```

2. 确认计划返回的起点、目标和速度后，`sdk_apply_joint_target` 用该 `plan_id` 重新检查反馈并提交一次。计划有效期为 120 秒。
3. 用 `sdk_target_feedback` 查看实际角度、各轴误差和到位判断。发送帧的回执和到位状态分别返回。如果发送结果不明确，先读取反馈。

高层 SDK 关节工具使用度，末端位姿按 `[X, Y, Z, RX, RY, RZ]` 排列，前三项用毫米，后三项用度。底层 `sdk_call` 使用相应厂家方法的原生单位。ROS 底层位置命令通常使用米和弧度，`ros_plan_joint_target` 使用度。[末端运动与夹爪参数](SDK_MOTION.md) · [桌面功能与 CAN 指令对照](ACTIONS.md)

### 保存和执行轨迹

通过 `path_save` 保存以关节目标（J）、末端点位（P）或末端直线（L）组成的路径。先用 `path_preview` 查看路径和版本，再用 `path_start` 创建运行记录。每次 `path_advance` 提交一个点，由 `path_feedback` 检查到位后再继续。需要画线时，可用 `path_drawing` 将二维毫米坐标、工作平面、笔尖姿态和抬笔高度换算成直线目标。轨迹预览检查输入与编码，实际可达性和路径空间取决于机械臂、工具和现场布置。现场紧急情况使用实体急停。[轨迹、示教点与绘图示例](PATHS.md)

## 支持范围与离线验证

- SDK 清单基于松灵 Python SDK 0.7.0a1。Legacy、V2 各有 71 个目录项，V3 有 77 个。ROS 目录覆盖已固定版本的 Noetic 和 Foxy，共索引 42 个启动文件。[SDK 源码](https://github.com/agilexrobotics/piper_sdk/tree/b847e5393a7ce6ff8508d713eca7bdd3a42421b4) · [Noetic 源码](https://github.com/agilexrobotics/Piper_ros/tree/ac41fcbcdda598f01b51cf6175ed9a24d0dacadc) · [Foxy 源码](https://github.com/agilexrobotics/Piper_ros/tree/02c65bb66a2a3f0b1638f0c166659f0468e1fc6e)
- 本地轨迹库存储 JSON。ArmRobotUA 私有 `.log` 轨迹包互导、灯光和固件刷写目前未实现。
- 开发验证覆盖 MCP 客户端连接、虚拟 CAN 命令和反馈、ROS 消息替身，以及 Windows 松灵适配器的模拟驱动。真机适配、机械臂到位表现和现场 ROS 通信仍需联机核对。

安装 `requirements-sdk.txt` 后，在项目根目录使用虚拟环境中的 Python 执行：

```shell
python -B -m unittest discover -s tests
python -B tests/check_sdk_offline.py
python -B tests/check_sdk_targets.py
```

这些测试使用虚拟总线或模拟反馈。Windows 驱动的独立测试步骤见 [SDK 验证说明](SDK.md)。
