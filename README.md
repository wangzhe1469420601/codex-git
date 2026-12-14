# 机械臂2

[实施计划](docs/plan.md) · [运动学](docs/frames.md) · [固件](docs/firmware.md)

## 本机模拟

在项目根目录使用带 NumPy 的 Python 3.10+。此电脑已有 D:/arm-rebuild-20261129/.venv/Scripts/python.exe。默认解释器没有 NumPy。无需安装 CLI 即可运行：

```powershell
$py = 'D:/arm-rebuild-20261129/.venv/Scripts/python.exe'
& $py -m arm2.cli serve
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

- python -m pytest -q：20 项通过，含 C++ 原生协议模拟器；新检出需先按固件说明构建模拟器，否则该项跳过。ESP32 roarm_l0 编译及 native/check_jog.py 通过。PlatformIO 使用本机已有 ArduinoJson 库路径。
- 浏览器模拟组合键 Q/W 同时运动，松开 Q 后肩部继续，松开 W 后空闲。测试宽度 380、1280 px 无页面横向溢出。
- python bench.py：仅在独占空闲模拟器使用，会改变模拟姿态。100 次双关节非零请求，SDK 往返受理延迟中位 0.217 ms、P95 0.385 ms、最大 1.318 ms；服务处理至首次模拟更新中位 8.576 ms、P95 9.756 ms、最大 10.283 ms。不代表物理位移、串口或板端时延。
- dev50 低层 WireSession 注入字节流；hello/begin/Jog/stop 已与原生模拟器对接。服务与固件是分开的验证层，尚未连接实机后端。模拟速度不可直接下发，板端 Jog 最大 40 tick/s，约 3.52 度/秒。板端 Jog 夹爪固定；模拟的主动 HOME、夹爪、MoveJ/L、TCP 不能视作实机支持。后续需落实控制服务到板端调度、状态同步、轨迹传输和停止仲裁，并验证采样、加减速、停止距离及方向零位。
- 未刷板、未连接设备、未开展补偿实验。实机阶段另行批准。

