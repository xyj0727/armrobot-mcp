# PiPER 官方 Python SDK 接口

MCP 通过 Python 脚本和 CAN 适配器直接向 PiPER 控制器发送指令。SDK 清单和原生参数预览也可在未安装厂家 SDK 的开发机上使用。[对应上游源码](https://github.com/agilexrobotics/piper_sdk/tree/b847e5393a7ce6ff8508d713eca7bdd3a42421b4)

## 配置

在运行本 MCP 的 Python 环境安装已核对的源码版本。该提交的包版本为 `0.7.0a1`。

```sh
python -m pip install "piper_sdk @ git+https://github.com/agilexrobotics/piper_sdk.git@b847e5393a7ce6ff8508d713eca7bdd3a42421b4"
```

Windows 使用松灵 USB-CAN 时，再安装厂家发布的 python-can 接口。MCP 也提供包含此 Windows 依赖的 `requirements-sdk.txt`。插件版本为 0.1.0，声明支持 Python 3.6 及以上、python-can 3.3 及以上，随包提供 x86 与 x64 两套 DLL，按 Python 进程位数选择。原生 ARM64 Python 需要匹配的 DLL，目前这个发行包提供的架构限于 x86/x64。此 MCP 的虚拟适配器集成已在 Windows x64、CPython 3.14.6 验证。[官方 Windows 接口](https://github.com/agilexrobotics/python-can-agx-cando/tree/fbd76e5c3e6b6d9b30eeb0610c5b595994d8ad94)

```powershell
python -m pip install "python-can-agx-cando @ git+https://github.com/agilexrobotics/python-can-agx-cando.git@fbd76e5c3e6b6d9b30eeb0610c5b595994d8ad94"
```

在 MCP 服务启动环境设置下表各项。现场应让同一设备只接受一个控制端的指令；断开 ArmRobotUA 与该适配器的连接后，其窗口可以保持打开。USB 设备的驱动、固件和 python-can 后端需要匹配。

| 启动环境变量 | 含义 |
| --- | --- |
| `ARMROBOT_CONTROL_BACKEND=sdk` | 将物理 CAN 的控制权交给 SDK |
| `ARMROBOT_SDK_PROTOCOL` | 按控制器固件文档选择 `legacy`、`v2` 或 `v3`；命令表和反馈格式随之切换 |
| `ARMROBOT_SDK_CHANNEL` | Windows `agx_cando` 选择十进制 USB 适配器索引，从 `0` 开始。Linux SocketCAN 选择已按 1 Mbit/s 配置的接口，例如 `can0` |
| `ARMROBOT_SDK_BUS` | Windows 默认 `agx_cando`，Linux 默认 `socketcan`。也可显式选择 `slcan`、`gs_usb`、`pcan` 和进程内测试用的 `virtual`。适配器专属运行库需在现场安装 |
| `ARMROBOT_SDK_WRITES=1` | 允许设备写入。缺省时可以读状态、发查询及更改本地反馈处理选项 |
| `ARMROBOT_SDK_CARTESIAN_LIMITS` | 可选 JSON 对象。启用时填写 `X,Y,Z,RX,RY,RZ` 六项，每项为 `[最小值, 最大值]`，单位依次为 0.001 mm 和 0.001° |

同一 MCP SDK 会话仅持有一个通道；多个 SDK 会话不能重复打开同一台主机上的同一后端及通道。其他程序或其他主机仍须由现场协调。关闭 SDK 会话释放通讯，不会给设备发停机命令。

Windows 也可调用 `sdk_configure_connection`，选择协议、`bus="agx_cando"` 并填写 `channel="0"` 等实际索引。该工具只保存会话设置。显式调用 `sdk_open` 才以 1 Mbit/s 启动适配器，使用正常模式并关闭回环及自收发。多适配器现场应核实设备索引，关节反馈收到后再使用运动接口。

## 调用

| MCP 工具 | 用法 |
| --- | --- |
| `sdk_catalog` | 列出所选协议的全部操作。传入 `operation` 返回参数名、类型、默认值、枚举及对应版本源码位置 |
| `sdk_open` | 打开配置的适配器，开始被动收包。收到设备反馈前只报告传输已打开 |
| `sdk_read` | 读取缓存、版本或本地参数，如 `{"operation":"GetArmJointMsgs"}`。缓存时间戳为 0 表示尚无样本 |
| `sdk_call` | 输入 `operation` 和命名参数 `arguments`。默认仅预览；`execute=true` 执行一次。预览验证输入格式，设备状态及硬件限位在执行时检查 |
| `sdk_close` | 关闭接收线程与 CAN 通道，释放独占锁 |
| `sdk_plan_joint_target` | 以度为单位预览一个或多个关节的绝对/相对目标和指定速度，其余轴保持实测角度；需要时查询六轴硬件限位 |
| `sdk_apply_joint_target` | 按计划设定 MOVE J 和速度，等新状态确认模式后发送一次完整关节目标 |
| `sdk_target_feedback` | 比较计划目标和发送后采集的六轴角度、运动状态，返回误差和到位判定 |

例如，预览“J3 正转 12.5°，速度 17%”可调用 `sdk_plan_joint_target({"values_deg":{"J3":12.5},"relative":true,"speed_percent":17})`。六个角度和控制器状态均需要一秒内的反馈。返回值含六轴起点、目标与有效期 120 秒的 `plan_id`。执行工具重新检查六轴位置、驱动状态和限位，写入速度并提交目标。控制器提供模式和角度反馈；速度返回值代表下发值。计划只消费一次，通讯结果不明时继续读取 `sdk_target_feedback`。手动断开并重开后只允许观测，原计划不能执行。机械臂尚未使能时可以预览，执行前须已有六轴使能反馈。

点位、直线、圆弧和夹爪工具的输入单位、调用方法及固件条件见[末端运动与夹爪接口](SDK_MOTION.md)。

首次读状态可依次调用 `sdk_open`、`sdk_read(GetArmStatus)`、`sdk_read(GetArmJointMsgs)`。需要设备限位时以 `sdk_call` 执行 `SearchAllMotorMaxAngleSpd`，再用 `sdk_read(GetAllMotorAngleLimitMaxSpd)` 检查六个电机的结果。应答是异步到达的，未收到的条目为 `null`。这些查询不使能机械臂。SDK 模式不会自动接管桌面软件已设置的速度。

## 功能和单位

| 功能 | SDK 操作举例及单位 |
| --- | --- |
| 状态与诊断 | 设备控制模式、运动状态、关节角、末端位姿、各驱动器的电流/温度/故障、夹爪、应答、固件与 CAN 帧率。原始状态枚举返回数值和名称 |
| 运动和模式 | `ModeCtrl`、`MotionCtrl_1`、`MotionCtrl_2`、`JointCtrl`、`EndPoseCtrl`、`MoveCAxisUpdateCtrl`、`JointMitCtrl`，以及急停与恢复、使能与失能、设备复位、示教、轨迹和主从回零。发送关节目标时六轴均为绝对角，单位 0.001°。MIT 位置为 rad |
| 夹爪 | `GripperCtrl` 宽度为 0.001 mm，力矩为 0.001 N·m。`GripperCtrl_V3` 在角度模式下使用 0.001°。夹爪清错、设零、示教器倍率与行程依固件支持 |
| 参数 | 查询和设置电机限位/速度/加速度、末端速度/加速度、碰撞防护、载荷、主从模式与偏移、反馈开关、关节设零和错误清除。设备角度限位单位为 0.1°。电机最大速度在 V1.5-8 之前按 0.001 rad/s 换算，此后按 0.01 rad/s 换算 |
| 本地计算与过滤 | 正运动学开关与结果、反馈过滤、SDK 本地关节和夹爪范围。SDK 关节范围用 rad，夹爪宽度范围用 m，V3 夹爪角度范围用 °。本地范围随 SDK 会话释放 |
| V3 扩展 | V3 夹爪目标和反馈、逆解关节反馈、夹爪角度范围、V3 运动模式及 MIT 力矩编码。[V3 实现](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/interface/piper_interface_v3.py) |

运动请求须与操作者当前指令一致。请求失能或复位时，臂可能因失去保持力而下落。电机最大速度等设置会写入驱动器；一般速度百分比调整使用运动模式指令的 `move_spd_rate_ctrl`。末端目标为六个有符号 32 位整数，可选现场轴范围进一步限制目标。工具返回是否检查了现场范围。目标点的通过不代表已核查整段路径上的障碍物。

关节、笛卡尔和 MIT 运动核对控制模式、设备故障、六个驱动器逐个的新近状态与使能反馈。关节目标再与 SDK 和设备实际返回的角度限位比较。更改硬件限位后需重新查询。软件停止请求可在控制器状态反馈中断时尝试发送。命令结果列出适配器接收的帧数。没有发出帧或部分发送失败会报错；实际到位、停止或参数落盘须通过反馈或现场观测验证。

## 覆盖与复核

对该提交的每个接口类进行公开方法签名比对。Legacy 与 V2 目录各含 71 项，V3 含 77 项。每个目录中的 `SetInstructionResponse` 自 SDK 0.5.0 起已废弃，上游只记录日志。执行它会返回明确的“已废弃”错误。实例管理、创建/连接/断开 CAN 的方法由连接工具接管。原始总线返回值和直接注入接收帧的内部入口未向 MCP 暴露。[Legacy 接口](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/interface/piper_interface.py) · [V2 接口](https://github.com/agilexrobotics/piper_sdk/blob/b847e5393a7ce6ff8508d713eca7bdd3a42421b4/piper_sdk/interface/piper_interface_v2.py)

在安装上述 SDK 的环境运行 `python tests/check_sdk_offline.py` 可复测三个协议。测试仅使用 python-can 的虚拟接口，向接收端提供合成状态和电机限位，检查所有目录项的调度、输入校验、读取、命令编码与帧提交、无反馈和失效反馈拦截、范围以及零帧错误。它不连接实体适配器。设备是否实现对应指令，取决于固件和附件。

运行 `python tests/check_sdk_targets.py` 可复测高层关节控制。虚拟设备按下发的速度与目标帧反馈状态和角度。测试检查单轴相对运动、其余五轴保持、到位、重复提交拦截、缺少角度反馈，以及模式切换未获反馈时的处理。

Windows 适配器回归命令为 `python tests/check_cando_offline.py <官方插件源码目录>`。该测试使用厂家仓库的模拟 DLL 与接收端，核对真实 python-can 入口、索引和比特率、关闭回环、状态接收、查询编码及设备释放。运行期间不会访问 USB 设备。
