# PiPER 的 ROS 接口

`ros_catalog` 在本机即可查询各版本的消息定义和 PiPER 启动文件。运行时工具连接指定的 Linux ROS 工作区。Noetic 走 ROS1，Foxy 走 ROS2。程序会校验实际加载的 `ROS_DISTRO`。用户给出的两条旧分支地址已由 GitHub 重定向到现分支。[Noetic 驱动源码](https://github.com/agilexrobotics/piper_ros/blob/ac41fcbcdda598f01b51cf6175ed9a24d0dacadc/src/piper/scripts/piper_ctrl_single_node.py) · [Foxy 驱动源码](https://github.com/agilexrobotics/piper_ros/blob/02c65bb66a2a3f0b1638f0c166659f0468e1fc6e/src/piper/piper/piper_ctrl_single_node.py)

## 配置

在对应 Linux 环境按上游说明构建工作区，使系统 Python 3 能导入生成的 `piper_msgs`。Noetic 使用 catkin 及 `devel/setup.bash`，Foxy 使用 colcon 及 `install/setup.bash`。需要实机驱动时，在 Linux 侧准备正确的 CAN 设备。已有 ROS 节点的远程图也可经本地工作区访问，按站点配置 ROS1 master、主机可达地址或 ROS2 domain 和 DDS 网络。[Noetic 构建说明](https://github.com/agilexrobotics/piper_ros/tree/ac41fcbcdda598f01b51cf6175ed9a24d0dacadc) · [Foxy 构建说明](https://github.com/agilexrobotics/piper_ros/tree/02c65bb66a2a3f0b1638f0c166659f0468e1fc6e)

把相应变量合并到 Codex 已有的 armrobot MCP 环境配置。下列路径和 WSL 实例名是示例。使用一套 ROS 时仅需设置对应的一组。Windows 版 MCP 需要 WSL 环境，Linux 版只需 setup 路径。setup 脚本由运行环境的管理员管理，应同时加载所需的 ROS 基础环境、工作区、依赖和网络设置。

```toml
[mcp_servers.armrobot.env]
ARMROBOT_CONTROL_BACKEND = "ros"
PIPER_ROS_NOETIC_WSL_DISTRO = "Ubuntu-20.04"
PIPER_ROS_NOETIC_SETUP = "/home/operator/noetic_ws/devel/setup.bash"
PIPER_ROS_FOXY_WSL_DISTRO = "Ubuntu-Foxy"
PIPER_ROS_FOXY_SETUP = "/home/operator/foxy_ws/install/setup.bash"
```

重载服务后，先调用 `ros_graph(distro="noetic")` 或 `ros_graph(distro="foxy")`，再用 `ros_feedback` 读取 `arm_status` 和 `joint_states_single`。首次配置可只读检查。需要通过 ROS 发送命令或管理节点时，才将控制后端选择为 `ros`。使用 GUI、SDK 或其他现场控制器时，须在现场切换总线控制权。

官方启动项将 `joint_ctrl_single` 重映射到绝对话题 `/joint_states`，同一个 ROS 图里的其他控制器也可能订阅它。多臂系统应使用各自的控制话题。通过 `PIPER_ROS_<NOETIC|FOXY>_NAMESPACE` 和 `PIPER_ROS_<NOETIC|FOXY>_JOINT_TOPIC` 明确命名空间和绝对关节命令话题。`ros_run_driver` 会同时应用两项设置。外部启动的驱动需采用一致的重映射。仿真与实机宜使用独立的 ROS 图。

## 工具与上游接口

| 操作 | 对应的 MCP 工具 | 支持范围 |
| --- | --- | --- |
| 枚举、诊断、读新消息 | `ros_catalog`、`ros_graph`、`ros_feedback` | 两版均有状态、关节和末端位姿。Noetic 另有欧拉位姿、MuJoCo 关节反馈。Noetic 末端四元数消息带时间戳，Foxy 该消息没有时间戳。 |
| 关节、末端和使能 | `ros_command_joints`、`ros_command_pose`、`ros_enable` | 两版均支持。关节为 6 个绝对弧度值，速度为 1–100 的百分数。末端为 XYZ 米及 RPY 弧度。使能支持服务或 `enable_flag` 话题。 |
| 停止、复位、屏蔽输入、回零、夹爪 | `ros_stop_or_reset`、`ros_block_arm`、`ros_go_zero`、`ros_gripper` | Noetic 驱动提供独立服务。Foxy 只定义 `enable_srv`。屏蔽驱动的部分输入和结束软件进程都不能证明机械臂已停止。 |
| MoveIt、逆运动学、仿真 | `ros_run_moveit_service_node`、`ros_moveit`、`ros_run_pinocchio`、`ros_command_pose`、`ros_sim_joint` | Noetic。MoveIt 支持 arm、gripper、piper 和 endpose 四项。Pinocchio 使用 `pin_pos_cmd`。MuJoCo 和 Gazebo 通过各自的话题接受单关节命令。 |
| 参数和节点管理 | `ros_driver_parameter`、`ros_launch`、`ros_run_driver`、`ros_launch_jobs`、`ros_stop_launch` | 可运行目录列出的 39 个 Noetic 和 3 个 Foxy 的 PiPER 启动文件。后台进程由本 MCP 实例管理。参数写入回报说明参数服务器的值，多数驱动参数在节点启动时读取。 |

## 驱动行为

- `ros_command_joints` 和直接的 `pos_cmd` 发送前，核对新到达的状态消息和目标驱动订阅者。反馈必须表明处于 CAN 控制、无错误、已到位。工具单次发布，回复 `published_once` 表示话题已发布。要确认运动完成，继续读 `arm_status` 并对照关节角或末端位姿。
- Foxy 的关节回调会将缺少的夹爪位置解释为零，接口要求明确给出夹爪输入。Foxy 开启 RViz 控制时，该输入会乘以 2。Noetic 的 `gripper_val_mutiple` 会改变输入倍率。在 Noetic 省略夹爪输入即可保持夹爪原状。
- 官方两个驱动的直接末端命令均固定使用 50% 速度，并可能驱动夹爪。Noetic 的回零服务也使用固定 50%。单关节按指定慢速移动时，应读取其他关节当前值，用 `ros_command_joints` 发一个六关节目标。
- Pinocchio 成功解算后，会向关节话题发 6 个关节目标，并将夹爪输入设为零。此工具要求配置其 Python 依赖并保留上游源工作区的相对模型路径。MoveIt 需有相应规划组、控制器和规划节点，部分上游服务回调即使执行失败也可能返回成功。夹爪规划回调未应用速度和加速度比例。[Pinocchio 源码](https://github.com/agilexrobotics/piper_ros/blob/ac41fcbcdda598f01b51cf6175ed9a24d0dacadc/src/piper/scripts/piper_pinocchio/piper_pinocchio.py) · [MoveIt 服务源码](https://github.com/agilexrobotics/piper_ros/blob/ac41fcbcdda598f01b51cf6175ed9a24d0dacadc/src/piper_moveit/moveit_ctrl/scripts/joint_moveit_ctrl_server.py)
- `ros_launch` 接受目录中声明的参数。带自动使能参数的文件默认传 `auto_enable=false`。Foxy 上游启动文件把夹爪参数拼成 `girpper_exist`，节点实际读取 `gripper_exist`。要显式指定有无夹爪，使用 `ros_run_driver`。离开 MCP、请求超时或节点进程退出后，重新读取现场状态再决定后续动作。[Foxy 启动文件](https://github.com/agilexrobotics/piper_ros/blob/02c65bb66a2a3f0b1638f0c166659f0468e1fc6e/src/piper/launch/start_single_piper.launch.py)

本次开发已离线核对两个控制节点声明的全部话题和服务、PiPER 启动清单、自定义消息字段及 FastMCP 注册。两种 ROS Python 传输使用替身测试。本机缺少 WSL 和可连接的 ROS 图，实机通讯、实际规划执行以及 RViz、MuJoCo 和 Gazebo 启动结果需在相应环境验收。
