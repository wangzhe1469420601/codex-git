# 机械臂2

[实施计划](docs/plan.md) · [运动学](docs/frames.md) · [固件](docs/firmware.md)

## 本机模拟

在项目根目录使用带 NumPy 的 Python 3.10+。此电脑已有 D:/arm-rebuild-20261129/.venv/Scripts/python.exe。默认解释器没有 NumPy。无需安装 CLI 即可运行：

```powershell
$py = 'D:/arm-rebuild-20261129/.venv/Scripts/python.exe'
& $py -m arm2.cli serve --native
```

打开 http://127.0.0.1:8765/ 。另一个终端运行 python -m arm2.cli status 或使用下列 SDK。控制服务只驱动模拟器，不打开任何串口。使用同一个 Arm 实例复用连接；单次 CLI 有额外解释器启动时间。状态为最新快照，最近 512 个运动请求可查；accepted 不是完成。模拟 Jog 须在 150 ms 内续发，建议每 80 ms 更新同一实例，全松开直接 stop。四轴单位为度及度/秒，TCP 为毫米及毫米/秒，俯仰角为度，夹爪为 tick。没有 HOME 相对角。

```python
from arm2 import Arm
arm = Arm()
print(arm.status())
key = arm.move_j([1, 0, 0, 45])["id"]
print(arm.result(key))
```

## 离线验收 2026-12-15

- 先按固件说明编译原生模拟器。--native 调用本机 C++ 模拟器，不是实物；去掉该选项使用纯 Python 模型。可用 --port 8766 serve --native 指定端口。停止后 SDK 必须在原保持循环结束、状态空闲后显式 arm.rearm()，不得自动重试旧动作。
- python -m pytest -q：29 项通过，含原生协议、整段轨迹预检、非理想双肩反馈、跨来源停止、故障回归。ESP32 roarm_l0 构建和 native/check_jog.py 通过。原生模拟 1 秒 50 周期，单轴 40 tick/s 含加速时写入 38 次，非实机频率。
- 浏览器原生模拟 Q/W 同时运动，另一端停止后保持按键 720 ms 未重启。反馈约 22 Hz，连续记录可导出。夹爪和 HOME 完成时核对完整接触状态。
- python bench.py 仅在独占空闲原生模拟器运行，会改变姿态。100 次双轴 Jog 往返受理 P95 0.341 ms，首帧下发确认 P95 9.802 ms，首个模拟目标写入计数变化 P95 58.354 ms、最大 118.834 ms。未测物理速度、停车或 USB 延迟。
- 原生模拟已联通 Jog、TCP、MoveJ/L、夹爪、HOME 和停止。Jog 上限 40 tick/s，轨迹启动缓冲 300 ms。实机串口后端未启用，尚无真实反馈验证。
- P9 需独占设备，确认原固件和回退条件、现场空载及可立即断电，再另行批准刷写、通信检查与一次上电 HOME。记录供电、启动次数、六路目标及停稳读数，异常、失联或重复动作立即终止，不进入 Jog 或自动搬运。P10 至 P12 逐阶段确认；P13 等待外部补偿模型。

