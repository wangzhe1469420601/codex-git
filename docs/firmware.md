# 机械臂 2 固件

来源为本机 dev49-from47-1215 固件工作副本。默认环境 roarm_l0，版本 2.0.0-rc.9-dev.50，协议 arm-rebuild/1，115200 波特 JSON 行。复用 dev49 的冷启动供电见证、HOME、静止接管、肩部配对及停止反馈。上电可能触发自动 HOME；本次没有刷机、接线或实机验收。

## 连续运动

通过 hello 获取 status.session_id，begin 通过现场确认并成功接管后，用递增 seq 和当前 session_id 发送 op=jog。v 是底座、肩主、肘、腕的四个整数速度，单位 tick/s，范围 -40 至 40，肩从反向同步，夹爪固定。单轴退出将对应速度置零，其余轴原样续发。成功短回复含 seq、ok、error、p；p 是最近采样的六路位置，不代表新采样或到位。

板端按 20 ms 最小间隔积分，保留小数 tick。建议主机每 20 ms 发送最新向量，不排队补发。普通心跳不能替代 jog；150 ms 无有效 jog 触发 jog_timeout，单次上限 120 s。全松开立即发 stop，等待停止反馈 stop_evidence.verified，不能把收到 stop 回复当作已停。原定时轨迹与 jog 互斥；L0 的 completed 仅表示静稳及目标寄存器验证，不是位置精度合格。

## 离线复现

在 firmware 目录运行以下命令，使用本机已有的 ArduinoJson 头文件，未随仓库分发：

```powershell
g++ -std=c++17 -DEXPERIMENT_L0 -Iinclude -ID:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src native/protocol_cli.cpp -o dev50test.exe
python native/check_jog.py ./dev50test.exe
```

模拟器用合成冷启动和理想反馈，测试多轴更新、变速、退出、通讯超时与正常停止。它不验证串口时延、实际 50 Hz 达标率、机械制动距离或 ESP32 总线驱动。
