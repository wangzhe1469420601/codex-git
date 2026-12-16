# 机械臂2

[实施计划](docs/plan.md) · [运动学](docs/frames.md) · [固件](docs/firmware.md)

## 本机模拟

在项目根目录使用带 NumPy 的 Python 3.10+。此电脑已有 D:/arm-rebuild-20261129/.venv/Scripts/python.exe。默认解释器没有 NumPy。一个后台同时提供浏览器手动控制和命令行调用：

```powershell
$py = 'D:/arm-rebuild-20261129/.venv/Scripts/python.exe'
& $py -m arm2.cli serve --native
```

打开 http://127.0.0.1:8765/ 。另一个终端运行 python -m arm2.cli status 或使用下列 SDK。控制服务只驱动模拟器，不打开任何串口。使用同一个 Arm 实例复用连接；单次 CLI 有额外解释器启动时间。状态为最新快照，最近 512 个运动请求可查；accepted 不是完成。模拟 Jog 须在 150 ms 内续发，建议每 80 ms 更新同一实例，全松开直接 stop。四轴单位为度及度/秒，TCP 为毫米及毫米/秒，俯仰角为度，夹爪为 tick。没有 HOME 相对角。

### 统一后台入口

`serve` 支持四种后台。`sim` 是 Python 离线模型，`native` 是统一固件原生模拟器，`observe` 连接串口后只读观察真实设备，`manual` 连接统一固件并启用真实设备手动控制。默认是 `sim`。

```powershell
# 浏览器手动控制和 CLI 共用 Python 模拟后台
& $py -m arm2.cli serve --backend sim --port 8765

# 浏览器手动控制和 CLI 共用原生模拟后台
& $py -m arm2.cli serve --backend native --port 8765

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

## 统一固件离线验收 2026-12-15

先按 [固件说明](docs/firmware.md) 编译 firmware/unified.exe。上面的 --native 使用 dev54-arm2 原生模拟。腕部零位改为 2560 tick，旧示教点必须按原始六路 tick 重算。没有原始读数时请重新标定。模型仍需独立外测。

串口依赖 pyserial。serve --observe PORT 选择 dev53 只读面板，追加 --unified 切换到统一固件。默认不枚举端口、不接管。状态经 115200 波特串口轮询，缓存间隔至少 250 ms，不能用页面刷新率推断实机反馈频率。观察模式禁用所有运动和停止按钮。故障、断连或版本不符时不自动重试运动。SerialLink.acquire 仅供另行批准的底层调用，要求显式确认和有效静止状态，调用方负责独占、心跳和验停。

38 项测试通过，包含两个原生模拟程序。使用 dev53 的 d945b55 源码按固件文档的编译方式生成 firmware/reference53.exe。未提供相应模拟器时测试会跳过。历史状态解析 228 条，包含 5 条故障和 6 条限时观察。见 [肘部复核](docs/evidence.md)。补偿程序的补丁只在临时副本验证。本次未连接设备、清障或刷板。

## 旧版模拟记录 dev50

- 先按固件说明编译原生模拟器。--native 调用本机 C++ 模拟器，不是实物；去掉该选项使用纯 Python 模型。可用 --port 8766 serve --native 指定端口。停止后 SDK 必须在原保持循环结束、状态空闲后显式 arm.rearm()，不得自动重试旧动作。
- python -m pytest -q：29 项通过，含原生协议、整段轨迹预检、非理想双肩反馈、跨来源停止、故障回归。ESP32 roarm_l0 构建和 native/check_jog.py 通过。原生模拟 1 秒 50 周期，单轴 40 tick/s 含加速时写入 38 次，非实机频率。
- 浏览器原生模拟 Q/W 同时运动，另一端停止后保持按键 720 ms 未重启。反馈约 22 Hz，连续记录可导出。夹爪和 HOME 完成时核对完整接触状态。
- python bench.py 仅在独占空闲原生模拟器运行，会改变姿态。100 次双轴 Jog 往返受理 P95 0.341 ms，首帧下发确认 P95 9.802 ms，首个模拟目标写入计数变化 P95 58.354 ms、最大 118.834 ms。未测物理速度、停车或 USB 延迟。
- 原生模拟已联通 Jog、TCP、MoveJ/L、夹爪、HOME 和停止。Jog 上限 40 tick/s，轨迹启动缓冲 300 ms。实机串口后端未启用，尚无真实反馈验证。
- P9 需独占设备，确认原固件和回退条件、现场空载及可立即断电，再另行批准刷写、通信检查与一次上电 HOME。记录供电、启动次数、六路目标及停稳读数，异常、失联或重复动作立即终止，不进入 Jog 或自动搬运。P10 至 P12 逐阶段确认；P13 等待外部补偿模型。

