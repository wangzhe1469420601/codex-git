# 机械臂2

[实施计划](docs/plan.md) · [运动学](docs/frames.md) · [固件](docs/firmware.md)

## 实机手动控制

在项目根目录使用带 NumPy 的 Python 3.10+。此电脑已有 D:/arm-rebuild-20261129/.venv/Scripts/python.exe。默认解释器没有 NumPy。一个后台同时提供浏览器手动控制和命令行调用：

```powershell
& .\tools\start_manual.ps1 -SerialPort COM3 -ServicePort 8765
```

打开 http://127.0.0.1:8765/ 。另一个终端运行 `python -m arm2.cli --port 8765 status` 或使用下列 SDK。后台连接真实 RoArm-M2，不提供离线模拟入口。四轴单位为度及度/秒，TCP 为毫米及毫米/秒，俯仰角为度，夹爪为 tick。没有 HOME 相对角。

网页优先显示基底 B 六向按钮、中文关节、夹爪与自然语言输入。实时值与绝对目标分开，点击“读取当前 B 坐标”才会填入目标。三维图和轨迹根据编码器和 CAD 推算。点动以按下时的俯仰为参考，直线移动默认把俯仰逐渐调到水平 0°，也可选择保持。自然语言通过本地控制服务解析。

维护后如果只想查看状态，启动脚本加 `-Standby`。这时等待用户点击“重新接管”，不会在启动时写入保持目标。默认启动在主板就绪时会接管，接管可能改变姿态。后台已运行时只需刷新网页。实机当前验证范围见[基底 X 后退记录](docs/manual-x-20261217.md)。

### 页面没有坐标时

| 页面提示 | 操作 |
|---|---|
| 后台状态读取失败 | 从 `http://127.0.0.1:8765/` 或 `http://localhost:8765/` 打开，点击“刷新状态”。直接打开 HTML 文件无法连接后台。 |
| 串口已断开 | 检查对应 USB 串口和主板供电，点击“重连串口”。服务只重开启动时指定的串口、核对设备并读取状态，不续发上一次动作。 |
| 等待接管 | 已能读取状态。确认现场安全并准备手动控制后，点击“重新接管”。 |
| 主板故障或停止未确认 | 先检查现场与主板故障信息。串口重连不能清除主板故障，也不能证明已经停稳。 |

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

CLI 和网页共用一个后台。持续点动默认每 40 ms 续发，允许间隔为 30–100 ms，结束时发送 `release` 保留租约。`stop` 会退出控制，现场确认后可在网页重新接管或运行 `arm2.cli rearm`。

```powershell
& $py -m arm2.cli status
& $py -m arm2.cli jog 1 0 0 0 --duration 2 --interval 0.08
& $py -m arm2.cli jog-tcp 0 0 5 --frame B --duration 1
& $py -m arm2.cli movej 0 10 -20 10
& $py -m arm2.cli grip 2600
& $py -m arm2.cli stop
```

`jog` 和 `jog-tcp` 不带 `--duration` 时只发送一次请求。手动控制使用统一固件 `dev54-arm2`。按住关节或坐标方向键时网页持续续发。按住夹爪按钮时分步开合，每步等上一动作结束。松开或页面失焦会请求释放。后台独立向主板续发点动，网页信号超过 140 ms 没更新就结束此次按压。固件仍保留 150 ms 点动和 900 ms 租约超时保护。发现异常后不能依赖旧请求恢复运动。

四项确认分别表示已经确认允许实机控制、工作空间已清空、物理停止装置可用，以及本次动作范围已经核对。串口观察模式不会获得控制租约。

```python
from arm2 import Arm
arm = Arm()
print(arm.status())
state = arm.status()
print(state["pose"], state["ticks"], state.get("verified"))
```

## 固件和实机验证

实机手动控制要求设备已经刷入 `dev54-arm2`。腕部零位改为 2560 tick，旧示教点必须按原始六路 tick 重算。没有原始读数时请重新标定。

串口依赖 pyserial。serve --observe PORT 选择 dev53 只读面板，追加 --unified 切换到统一固件。默认不枚举端口、不接管。状态经 115200 波特串口轮询，缓存间隔至少 250 ms，不能用页面刷新率推断实机反馈频率。观察模式禁用所有运动和停止按钮。故障、断连或版本不符时不自动重试运动。SerialLink.acquire 仅供另行批准的底层调用，要求显式确认和有效静止状态，调用方负责独占、心跳和验停。

2026-12-17 的早期底座试验曾连续收到 12 次成功回执，后续现场仍发生过 `jog_timeout`。新的 X 后退试验未发生超时，但出现明显的 Z 偏移。新增的基底点动偏差监测只完成软件验证，暂未通过实机直线精度验收。



### Windows 单进程启动

Windows venv 的 `python.exe` 是重定向启动器，任务管理器可能因此显示两个相同命令行的 Python 进程。它们实际是一个服务的父子进程。要让控制链路只出现一个真实后台进程，使用项目脚本启动

```powershell
& .\tools\start_manual.ps1 -SerialPort COM3 -ServicePort 8765
```

脚本读取 venv 的 `pyvenv.cfg`，直接启动基础 Python，并把 venv 的依赖加入 `PYTHONPATH`。后台仍通过 `127.0.0.1:8766` 的独占锁阻止第二个真实控制服务打开串口。第二个启动请求会返回 `control_service_already_running`，不会再尝试接管 COM3。

连续控制使用固件专用短 `poll` 快照续租，完整诊断状态只在明确读取时使用。
