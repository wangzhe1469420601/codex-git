# 主板升级工具 1.0.0

统一处理离线预检、应用区写入、读回核验、区外校验、USB/OLED 启动核验和记录归档。后续升级使用此入口，避免逐版复制完整执行脚本或临时编写补验脚本。工具不控制关节运动。

## 日常入口

在任意目录执行，默认只检查文件，不枚举串口、不接触主板：

```powershell
& 'D:/arms/releases/firmware_upgrade/upgrade.ps1'
```

默认读取 `D:/arms/releases/2026-11-28.json`；新发布清单用 `-Release 'D:/arms/releases/新的清单.json'` 指定。文件名中的日期不代表工具运行日期。工具读取目标版本自己的 `host/deploy_manual_range.py`，复用其已审查的旧固件基线、设备身份、断电前检和新版本启动检查。

**当前清单的 0.3.15 已安装。** 离线预检会显示 `already_installed=true`，执行入口拒绝重复刷写当前版本。本轮没有用新工具操作真实主板。

## 获得本次升级授权并确认现场准备后

确认机械臂有支撑、12V 断开、USB 保留，并明确接回动力后会自动回保存姿态。两个参数仅记录这次实际已确认的准备，不能代替用户授权或自动代表现场已准备好。

```powershell
& 'D:/arms/releases/firmware_upgrade/upgrade.ps1' -Action Run `
  -Release 'D:/arms/releases/新的清单.json' `
  -PreparedUsbOnly -AcknowledgePowerReturnMotion
```

一次调用依次完成：

1. 核验发布清单、固件/源码哈希、分区布局和完整旧镜像基线。
2. 确认电脑控制台空闲，校验注册 USB 适配器、旧固件、断开 12V、芯片与闪存身份。不抢占串口。
3. 主板端对完整闪存计算 MD5，与本地已核验旧镜像比较；一致后将该基线落盘并再次核对。
4. 应用区只写一次；每个块都只发送一次，不自动重刷或回滚。
5. 切换到 **115200**，逐字节读回完整应用覆盖区，包括填充区；再核对应用前后两个区段。
6. 全部匹配后才复位，使用该版本原有检查核验 USB、OLED、保存目标、供电和零舵机写入。
7. 关闭串口，生成阶段状态、耗时、每次尝试原始报告及脱敏公开报告。成功退出码 0；失败退出码 1。

新版省去每次通过串口下载约 16 MiB 完整闪存。备份标注 `verified_local_baseline_device_md5`，它是经主板全片校验匹配的本地基线，不能称为本次新下载的闪存。`-FullBackupRead` 可选用原有全量读取模式，要求新下载内容与基线逐字节相等。两种模式不一致都在写入前停止。

实际耗时由每次记录的 `elapsed_seconds` 和 `events` 给出。本轮没有执行硬件测速，不承诺固定秒数。以当前镜像为例，应用读回 360448 字节；省去的完整下载为 16777216 字节。

## 读回中断后的固定补验入口

工具会打印运行目录，默认在 `D:/arms/work/robot_control/firmware-upgrades/<version>-<time>-<id>`。仍保持本次已确认的 USB-only 状态时：

```powershell
& 'D:/arms/releases/firmware_upgrade/upgrade.ps1' -Action Verify `
  -RunDir 'D:/arms/work/robot_control/firmware-upgrades/实际运行目录' `
  -PreparedUsbOnly -AcknowledgePowerReturnMotion
```

补验只能接续**本工具创建**且全部写入块已确认完成、尚未尝试复位、停在应用或区外核验阶段的运行。它再次核对原镜像、完整备份、布局、版本部署依赖及工具源码绑定，再只读应用和区外数据；全部通过后完成尚未执行的复位和 USB 核验。没有闪存擦除/写入路径，也不发送舵机动作。原失败报告始终保留。

写入中断、复位结果不明、USB 启动失败、制品/工具改变或其他进程正在处理同一运行时，工具拒绝补验。补验不会自动循环；错误分类与下一步依据报告确定。ROM 下载状态没有应用供电传感器，因此补验前仍需用户确认保持 12V 断开。0.3.15 之前临时脚本生成的旧记录不自动导入。

## 查看记录与提交 Git

```powershell
& 'D:/arms/releases/firmware_upgrade/upgrade.ps1' -Action Status `
  -RunDir 'D:/arms/work/robot_control/firmware-upgrades/实际运行目录'
```

每次运行的目录结构：

```text
state.json                 最新阶段检查点；中断后依据
deployment-report.json     当前汇总结果，保留最初失败引用
app-only-plan.json         固定应用区计划
attempts/0001.json         每次尝试的原始报告，不覆盖
private-preupdate/         完整旧闪存，仅本地保留，不提交
public/                    脱敏报告、原尝试记录、计划、摘要
```

`public/` 只接受编号 JSON 尝试记录，排除私有备份和会话字段，可用于部署证据归档。工具不自动提交 Git、不改历史版本标签或发布清单。主聊天将本次公开证据和实际已安装状态纳入部署提交；后续版本的 `prepare()` 按实际归档位置引用已完成的部署报告。

USB 核验完成后才通知用户接回 12V。接电会发生自动回位；该次现场确认和随后的只读到位验收仍按项目原流程执行。工具的 `passed=true` 只代表本次升级和 USB 核验完成，不代表机械臂已回位或运动故障已解决。

## 离线验证

```powershell
& 'D:/orbbec-gemini2/.venv/Scripts/python.exe' -X utf8 -B -m unittest discover `
  -s 'D:/arms/releases/firmware_upgrade' -p 'test_*.py' -v
```

测试使用内存闪存、故障注入和禁止串口访问的真实清单预检。旧已发布 0.3.15 固件、电脑端 1.0.15 及其源码标签不因新增工具而变化。
