# ArmRobotUA MCP

Windows 上的本地 stdio MCP。通过 Microsoft UI Automation 连接当前用户已经打开的「ArmRobot调试终端」，调用 Qt 控件。运行期间请保留一个上位机主窗口，截图和按钮操作时恢复窗口。

| 工具 | 作用 |
| --- | --- |
| read_state | 读取界面显示的连接、底部实际模式、关节状态、速度、J1–J6、XYZ 和欧拉角 |
| window_snapshot | 获取该窗口 PNG |
| restore_3d_view | 点击「视角还原」 |
| set_speed | 设置速度百分比并回读 |
| enable_arm | 点击「使能」 |
| jog_joint_once | 调用指定关节的加或减按钮一次 |
| request_software_stop | 请求上位机执行软件急停 |

在新聊天中可以说“用 armrobot 读机械臂当前状态”。软件急停的响应取决于 Windows、上位机和 CAN 链路，紧急情况请直接使用现场急停。使能和点动会影响真机。请先按厂家流程进入 CAN 关节模式，确认底座固定、活动范围清空，现场人员可随时急停。工具检查底部实际状态、连接和 1%–5% 的试动速度。切换示教模式按厂家手册完成。

点动调用返回调用前后两次上位机读数。单击对应的角度由上位机决定。需要精确移动某个角度时，请勿把点击次数换算为角度。调用超时或结果不确定时先读取反馈，避免重复发令。界面反馈属于上位机显示值，断线时可能保留旧值。

## 配置

Windows PowerShell 5.1，Python 3.10 或更高版本。在安装依赖的 Python 环境中执行以下 PowerShell 命令。服务器通过本地标准输入输出通信。

```powershell
python -m pip install -r requirements.txt
$pythonExe = python -c "import sys;print(sys.executable)"
codex mcp add armrobot -- $pythonExe -B -X utf8 (Resolve-Path server.py).Path
codex mcp get armrobot
```

资料见[松灵 PiPER 手册](https://new.agilex.ai/raw/upload/20241017/%EF%BC%88%E5%B7%B2%E5%8E%8B%E7%BC%A9%EF%BC%89%E6%AD%A3-PiPER%E4%BD%BF%E7%94%A8%E6%89%8B%E5%86%8C_%E4%B8%AD%E6%96%87%E7%89%880925_52071.pdf)、[官方 SDK](https://github.com/agilexrobotics/piper_sdk)和 [Codex MCP 文档](https://developers.openai.com/codex/mcp/)。
