# RoArm-M2 OLED 修复：0.3.3

2026-11-27 已写入主板并完成应用读回及应用区外校验。主板回报 OLED 正常刷新，用户已确认屏幕亮起并能看到文字。配套 Arm Studio 1.0.3 已安装到 `D:\arms\outputs\robot_control\Arm-Studio-1.0\dist\ArmStudio`。

## 原因与修复

0.3.2 的实际启动程序没有初始化或刷新 OLED。对真实 `setup()` / `loop()` 使用 SSD1306 命令和显存模型测试，修复前失败信息为 `Cold boot never initialized the OLED I2C bus`。0.3.3 恢复 SSD1306 128×32、地址 0x3C、SDA 32 / SCL 33 的初始化和文本显示。

- 上电显示 `RoArm-M2 v0.3.3`、控制状态和反馈信息。
- 每次主循环最多发送一段 I2C 数据，像素数据每段 16 字节；I2C 配置超时为 5 ms。该配置经过编译和模拟验证，未用逻辑分析仪测量实际时序。
- 显示仅使用控制器缓存；没有为屏幕增加舵机查询或写入。
- 反馈超过 2 秒不再显示为实时电压或扭矩，长故障原因分页显示。
- 显示通信失败会锁定屏幕错误，不反复重试，也不改变控制器状态。
- `controller.h`、`control_bus.h`、`readonly_bus.h`、`hold_settle.h`、`home_route.h` 与 0.3.2 逐字节相同。现有上电保持和动作范围保持原逻辑。
- 协议 510 / 520 的反馈增加 `oled` 状态、帧数和最近完成帧时间。电脑端明确接受 0.3.2 / 0.3.3，未知版本仍拒绝。

## 验证与实际更新经过

ESP32 固件编译通过；电脑端 98 项离线测试、更新脚本 6 项离线测试通过。原有 C++ 回位范围与控制测试通过。OLED 测试执行真实启动入口，覆盖冷启动可见文字、状态显示、反馈过期、长故障分页、单次传输、屏幕缺失、通信超时和运行中失败；这些测试使用模型，不代表实物亮度或运动精度验收。

用户确认机械臂有支撑、断开 12V、保留 USB 后执行一次应用区更新。写入前原固件身份和舵机断联检查通过。写入起点 0x10000、镜像 333504 字节、覆盖 335872 字节；镜像读回一致，应用区以外校验通过。未刷 bootloader、分区表、NVS、OTA 选择或文件系统。

**更新脚本的启动验收曾失败，原始记录予以保留。** 脚本预期仅 USB 供电时应为等待状态且舵机写入计数为零，实际主板已完成上电保持。随后一次只读查询确认 0.3.3、OLED ready / error none、已完成 43 帧、六只舵机 12.0–12.2 V、扭矩开启、运动标志为零。用户确认期间已重新接回 12V，并确认屏幕亮起。因此这是供电状态与预期不符；应用写入与 OLED 功能已单独核实。

主板原有启动逻辑记录两次总线写入（目标一次、扭矩一次）。助手未发送额外保持、运动、回零或释放命令，未重刷或重试失败动作。更新前后肩部和肘部读数有所变化，期间有断电与现场支撑操作，未连续采样，不能把本次记录表述为全过程姿态不变。此前的到位超时原因仍未解决；刷机重启后的 ready 状态不构成动作问题验收。

最后已通过安装后的 1.0.3 EXE 做一次真实只读检测，识别 0.3.3 和全部六只舵机，完成后释放串口；没有建立控制会话。

最后一次读取（北京时间 22:53:24）主板已进入 `position_changed_while_holding`：腕部 ID 15 目标 2506 tick、实际 2501 tick，偏差 5 tick（约 0.439°），超过原有 4 tick 保持容差。六只舵机扭矩均开启，运动标志和报警位均为零。该故障予以保留，未发送恢复保持或动作命令；显示屏仍属于已修复并得到用户确认的功能。

## 文件

- `artifacts/roarm-servo-console-0.3.3.bin`：已写入镜像。
- `artifacts/manifest.json`：镜像哈希、屏幕参数和来源。
- `firmware/`：源码；`tests/`：离线测试；`host/deploy_oled.py`：默认仅生成离线计划。
- `evidence/deployment-usb-20261127/deployment-report.json`：一次真实更新的原始记录，含启动验收失败。
- `evidence/boot-check-followup.json`：后续真实只读反馈。
- `evidence/deployment-resolution.json`：供电变化、用户视觉确认与最终结论。
- `evidence/installed-app-verification.json`：安装后 EXE 的实际连通验证。

当前已经是 0.3.3。部署脚本仅接受起始版本 0.3.2，不能直接重用来再次刷写。原始完整备份及 0.3.2 源码、镜像保留在 `references`；本次覆盖区的恢复片段保存在部署记录目录，但不会自动回滚。

电脑端源码修改前备份：`D:\arms\work\robot_control\oled-before`。更新前完整程序目录：`D:\arms\work\robot_control\ArmStudio-before-oled-1.0.3`。

## 构建与测试

使用 `D:\arms\references\calibration_project\work\firmware-venv\Scripts\python.exe -m platformio run` 在 `firmware` 目录编译。电脑端 Python 环境不含 esptool，更新脚本应使用上述固件专用环境。不要手动调用通用上传命令跳过布局、身份和现场条件检查。

Adafruit 5×7 字体来自 GFX Library 1.12.4，提交 `e4df4cc64f6542744fbc95aa0aa909aa1b94de16`，授权保存在 `licenses/Adafruit-GFX-font.txt`。新增代码沿用项目 GPL-3.0-or-later 授权。
