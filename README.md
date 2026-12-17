# 机械臂2

[实施计划](docs/plan.md) · [运动学](docs/frames.md) · [固件](docs/firmware.md)

## 实机手动控制

在项目根目录使用带 NumPy 的 Python 3.10+。此电脑已有 D:/arm-rebuild-20261129/.venv/Scripts/python.exe。默认解释器没有 NumPy。一个后台同时提供浏览器手动控制和命令行调用：

```powershell
& .\tools\start_manual.ps1 -SerialPort COM3 -ServicePort 8765
```

打开 http://127.0.0.1:8765/ 。另一个终端运行 `python -m arm2.cli --port 8765 status` 或使用下列 SDK。后台连接真实 RoArm-M2，不提供离线模拟入口。四轴单位为度及度/秒，TCP 为毫米及毫米/秒，俯仰角为度，夹爪为 tick。没有 HOME 相对角。

网页是 3D 示教工作台。左侧显示机械臂、B 坐标网格、TCP 轴和实际轨迹，右侧提供中文关节控制、B 坐标绝对移动、夹爪和自然语言输入。自然语言通过本地 `/command` 接口解析后进入同一个真实设备控制器。

支持的自然语言动作包括：

```text
底座向左转 5 度
肩部抬高 3 度
沿基座 Z 正方向抬高 20 毫米
移动到基座坐标 x=360, y=0, z=220
张开夹爪
闭合夹爪并保持
停止运动
```

### 统一后台入口

`serve` 支持两种真实设备后台。`observe` 只读观察串口，`manual` 连接统一固件并启用真实设备手动控制。启动时必须明确选择一种后台。

```powershell
# 只读观察真实设备，网页中的运动按钮会被禁用
& $py -m arm2.cli serve --backend observe --observe COM7 --port 8765

# 真实设备手动控制，必须显式确认四项现场条件
& $py -m arm2.cli serve --backend manual --manual COM7 --port 8765 `
  --confirm --workspace-clear --physical-stop-ready --full-range
```

CLI 调用和网页使用同一套控制租约、停止和状态接口。持续 Jog 会自动续发，并在结束时发送停止请求：

```powershell
& $py -m arm2.cli status
& $py -m arm2.cli jog 1 0 0 0 --duration 2 --interval 0.08
& $py -m arm2.cli jog-tcp 0 0 5 --frame B --duration 1
& $py -m arm2.cli movej 0 10 -20 10
& $py -m arm2.cli grip 2600
& $py -m arm2.cli stop
```

`jog` 和 `jog-tcp` 不带 `--duration` 时只发送一次请求，适合由其他程序自行续发。真实设备手动控制只允许统一固件 `dev54-arm2`，启动时会获取独占控制租约。浏览器按住关节方向键会持续 Jog，松开立即发送停止。夹爪支持按住“打开”或“闭合”按钮连续控制，松开后保持当前位置。网页失去焦点、后台心跳超时或点击急停都会停止当前 Jog。

四项确认分别表示已经确认允许实机控制、工作空间已清空、物理停止装置可用，以及本次动作范围已经核对。串口观察模式不会获得控制租约。

```python
from arm2 import Arm
arm = Arm()
print(arm.status())
key = arm.move_j([1, 0, 0, 0])["id"]
print(arm.result(key))
```

## 固件和实机验证

实机手动控制要求设备已经刷入 `dev54-arm2`。腕部零位改为 2560 tick，旧示教点必须按原始六路 tick 重算。没有原始读数时请重新标定。

串口依赖 pyserial。serve --observe PORT 选择 dev53 只读面板，追加 --unified 切换到统一固件。默认不枚举端口、不接管。状态经 115200 波特串口轮询，缓存间隔至少 250 ms，不能用页面刷新率推断实机反馈频率。观察模式禁用所有运动和停止按钮。故障、断连或版本不符时不自动重试运动。SerialLink.acquire 仅供另行批准的底层调用，要求显式确认和有效静止状态，调用方负责独占、心跳和验停。

94 项自动测试通过，包含协议、服务租约、连续 Jog、运动学和固件标签检查。固件 roarm_l0 已通过 PlatformIO 编译。2026-12-17 在真实 COM3、`2.0.0-rc.9-dev.54-arm2` 上完成连续底座 Jog 验证，12 次续发全部成功，单次响应约 24–60 ms，释放后停稳且无故障。



### Windows 单进程启动

Windows venv 的 `python.exe` 是重定向启动器，任务管理器可能因此显示两个相同命令行的 Python 进程。它们实际是一个服务的父子进程。要让控制链路只出现一个真实后台进程，使用项目脚本启动

```powershell
& .\tools\start_manual.ps1 -SerialPort COM3 -ServicePort 8765
```

脚本读取 venv 的 `pyvenv.cfg`，直接启动基础 Python，并把 venv 的依赖加入 `PYTHONPATH`。后台仍通过 `127.0.0.1:8766` 的独占锁阻止第二个真实控制服务打开串口。第二个启动请求会返回 `control_service_already_running`，不会再尝试接管 COM3。

连续控制使用固件专用短 `poll` 快照续租，完整诊断状态只在明确读取时使用。
