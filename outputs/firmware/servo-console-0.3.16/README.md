# servo-console 0.3.16 离线候选

本版在原 `servo-console` 协议 2、115200 bps JSON 串口上增加关节目标控制，没有另起硬件通道。本目录只完成离线构建与测试，尚未刷入主板、未接通串口、未进行运动验收。另一聊天的 `arm-rebuild` 固件不属于本候选，不可混用。

上电、动力电源恢复、重新连接和故障后都不会自动执行 HOME。供电稳定后状态为 `released / explicit_current_hold_required`，等待用户确认当前位置保持；电脑端 `begin` 需要明确的 `allow_hold`、范围及现场确认，才能发一次 T521。故障不自动清除、不重试、不自动回退。

原保存姿态保持：ID11/12/13/14/15/1 = **2044/2009/2087/2080/2562/2522 tick**。`startup_profile.h` 的六目标及原记录 SHA 不变。T546 仍仅在明确确认后执行该保存姿态；新的配置化安全复位则可通过 T550 使用电脑端保存的六个独立目标。任何一种复位都不强制归零，不重新标定双肩。

## 同通道扩展

| 指令 | 字段（另含原 req/session/token） | 行为 |
|---|---|---|
| T550 | `targets`、`expected` 各含六个整数，按 `[11,12,13,14,15,1]`；`speed` 20–100 tick/s；`acceleration` 1–10 raw；`confirm="workspace_clear"` | 检查新鲜健康静止、保持目标身份、显式全范围许可、实际 EEPROM 与软限位交集及双肩配对，一次同步写入六目标 |
| T551 | 无额外字段 | 续约并返回反馈；500 ms 过期后不能复活旧动作 |
| T552 | 无额外字段 | 最多一次实测当前位置保持，连续三次反馈验证静止，保留扭矩 |

一次 STS SyncWritePosEx 报文同时下发六个独立目标、相同速度及所选加速度。这里的同步表示同时开始；没有按行程比例计算各轴速度，因此不承诺同时到达。舵机机械动态及真实停止时延需要后续实机验收。

到位要求六轴均在 ±8 tick 内且连续三次静止；任一轴超过 2.5 秒没有至少 2 tick 进展、总时限超出、目标身份变化、反馈或健康异常都会停止并锁存。总时限按最大行程/速度加 10 秒计算。普通停止、结束控制和断开均不发扭矩关闭，不使用 T=0。读取丢失时不凭旧坐标写停止目标；会报告停止未核验。已消费的启动目标及停止写入均不自动重发。

握手和每份反馈包含 `pose_control_policy="sync_absolute_targets-v1"`、能力标记、500 ms 看门狗、8 tick 精度及 `automatic_saved_home=false`。电脑端只接受精确 `roarm-servo-console-0.3.16` 及完整匹配的能力组合，旧版本不会收到新动作命令。

## 构建与离线测试

已有 PlatformIO 环境下，在本目录执行：

```powershell
python -m platformio run -d firmware
python tests/run_offline.py
```

`run_offline.py` 用已安装的 g++ 编译内存舵机测试，并运行正式 Python 客户端到正式 C++ API 的进程联调。测试进程只读写内存寄存器，不使用 pyserial 打开设备；不代表实机动力学已经验证。

电脑端回归在 `outputs/robot_control/Arm-Studio-1.0` 中执行：

```powershell
python -m unittest discover -s tests -v
```

主板升级必须另取得当次实机授权和断动力电源准备，并通过仓库统一入口 `releases/firmware_upgrade/upgrade.ps1`；本目录没有自动升级脚本。USB 协议核验与接电运动验收需要分开记录。
