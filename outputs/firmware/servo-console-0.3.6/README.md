# Servo console 0.3.6：五轴大范围长按控制

本目录是 2026-11-28 的本地开发交付，基于 0.3.5 干净源码创建。没有复制旧版 `.pio`、实机证据或私有备份；本目录中的 `.pio` 是本次重新编译产生的缓存。以下开发验证记录保留；后续主聊天已在用户明确批准后完成部署，实际状态见下一节。

## 2026-11-28 实际部署

主聊天已按本次授权完成0.3.5到0.3.6的一次应用区更新。更新前完整16MiB闪存与已验证旧版本一致；应用区读回、区外数据不变、OLED/USB启动核验通过。USB供电期间舵机写入数为0，范围许可默认关闭。用户随后确认接回12V，T510一次/T520三次确认ready、三次位置稳定、速度/运动标志为0、六只扭矩开启，bus_writes稳定为2（原有启动当前位置保持）；串口已关闭。主机未发送运动、扭矩、PID、死区或零点修改命令。主动大范围运动仍待用户操作验收，初始位置尚未保存。

证据：evidence/deployment-usb-approved-20261128/deployment-report.json、post-power-feedback.json；接电后只读脚本另通过4项离线检查。Git发布记录releases/2026-11-28.json记录真实部署及证据哈希。artifacts/manifest.json及原版本标签保留构建交付时的候选状态，不据此覆盖本节的后续实机记录。

## 原开发交付状态

- 构建标识：`roarm-servo-console-0.3.6`，协议 2。
- 镜像：`artifacts/roarm-servo-console-0.3.6.bin`，340,112 字节。
- SHA-256：`5b5f7db4ed5590f8206f524aeee737bad2a809a0017d7f12af56ec693cc6b1cd`。
- 本机原生 C++ 验证：7 个测试程序、9 次运行全部通过。
- 升级脚本：13 项离线测试通过；仅生成离线计划，未执行部署。
- ESP32 正式编译通过；源码哈希见 `artifacts/manifest.json`。
- 当前已安装硬件固件仍以主聊天的实机记录为准。本次不能据此声称大范围运动或既有底盘停滞问题已在实机解决。

## 协议与行为

握手 T510 新增 `manual_range_control: true` 和 `manual_range_profile: "roarm-gripper-a-factory-v1"`。状态新增 `manual_range_enabled`；每只舵机新增 `manual_min_ticks`、`manual_max_ticks`，由固定软件范围与当次读到的 EEPROM 限位取交集。

| ID | 关节 | 固定下限 tick | 固定上限 tick |
| --- | --- | ---: | ---: |
| 11 | 底盘 | 0 | 4095 |
| 12 | 肩部主舵机 | 1024 | 3072 |
| 13 | 肩部从舵机 | 1024 | 3072 |
| 14 | 肘部 | 1024 | 3071 |
| 15 | 腕部 | 700 | 3396 |
| 1 | Gripper-A | 2047 | 3150 |

无有效交集时，两个新增范围字段为 JSON `null`，该舵机带 `manual_bounds_error: "manual_range_limits_do_not_intersect"`。T540 明确拒绝启用；不伪造范围、不扩大 EEPROM、不更改零点。

T540 接收标准 `req/session/token`、`confirm: "manual_range_reviewed"` 和 `expected` 六个整数位置数组，顺序固定为 `[11,12,13,14,15,1]`。仅在 ready、未暂停、无正在进行的步进/回位/连续运动时允许。固件重新读取六只舵机，核对全部反馈不超过 100 ms、健康、扭矩已开、静止、位置与 expected 相差不超过 2 tick、目标身份未变、实际与目标相差不超过 4 tick，且实际和目标都在交集内。成功只设置 RAM 授权；目标、保持原点及总线写入计数不变。重复显式启用会重新核查。

T541 只接收标准身份字段。运动期间拒绝；静止时幂等清除 RAM 授权，不读取或写入舵机，不改目标/原点/扭矩，也不清除或替换已锁存故障原因。正常结束由电脑端先 T532 停止，再 T541 退出。

大范围授权仅扩展 T530 连续手动运动的总行程。保留 T531 心跳、T532 实测位置停止、500 ms 看门狗、20～100 tick/s、100 ms 停止反馈新鲜度、4 tick 到位容差及失败不重试。每次发送目标前均按最新 EEPROM 与固定软件范围检查，避免读到限位变化后继续使用旧轨迹。

肩部始终等量反向增加目标，保留测得的双舵机位置和。例如任务书中的主/从位置 2385/1699，相加为 4084，因此主舵机上限是 3060、从舵机下限是 1024；不会校正偏置以凑出肩部 90°。范围字段是逐舵机交集，电脑端还须结合双舵机约束计算肩部有效角度范围。

T522 离散步进、T529 已审阅回位、T521 保持以及 T525 力度调整在大范围模式下拒绝。大范围结束后，允许在旧保持原点 ±32 tick 以外静止保持；普通连续/离散/回位操作和重新保持拒绝，要求显式重新启用大范围模式，不能通过重新保持悄悄改原点。紧急释放仍只保留原有明确命令语义。

固件不保存或自动恢复电脑端“初始位置”文件。保存姿态是电脑端 T520 只读流程；本固件无保存触发运动、回零、目标修改或重新定义角度。重启授权清零，保留既有上电一次当前位置保持行为。

## 原厂角度依据

厂家 Gripper_ST 源码的角度换算可写为 `round(degrees * 4096 / 360) + 1024`，随后限制到 2047～3150 tick。原厂 OPEN=2047，CLOSE=3150。电脑端显示角度应为 `(ticks - 1024) * 360 / 4096`：

| 原始 tick | 原厂角度 |
| ---: | ---: |
| 2047 | 89.912109375° |
| 3020 | 175.4296875° |
| 3150 | 186.85546875° |

名义 90～180° 不覆盖源码的两个精确端点，不能把关闭端点换成 3072。固件协议仍使用原始整数 tick；角度换算由电脑端负责。腕部继续使用原 RoArm 源码的 700～3396 上下限。这些是源码软件范围，不是改装后真实空间的碰撞验收结果。

原厂依据位于项目 `collaboration/evidence/initial-20261128/factory-source/Gripper_ST/Gripper_ST/STSCTRL.h` 和 `references/calibration_project/outputs/servo-readonly-0.1.0/reference/RoArm-M2/RoArm-M2_module.h`；总契约为 `collaboration/plans/initial-20261128.md`。

## 离线复现与证据

```powershell
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' 'D:\arms\outputs\firmware\servo-console-0.3.6\tests\run_offline.py' --label review-native
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' -B -m unittest discover -s 'D:\arms\outputs\firmware\servo-console-0.3.6\tests' -p test_deploy_manual_range.py -v
```

ESP32 构建使用已有固件解释器，在本目录 `firmware` 下运行：

```powershell
& 'D:\arms\references\calibration_project\work\firmware-venv\Scripts\python.exe' -m platformio run
```

- `evidence/final-native-validation/report.json`：全部编译、运行退出码；同目录保存逐项日志。
- `test_manual_range.cpp` 覆盖 20 组五轴/双向/两档速度的完整端点行程，每组超过 64 tick；原厂夹爪两端点；肩部 4084 偏置与从舵机 EEPROM 截断；所有轴 EEPROM 交集；无交集；启用/退出零写入；无重定原点；未知字段/严格类型/失效身份；新鲜度、静止、扭矩、目标及状态拒绝；故障锁存；正常停止和看门狗；限位改变；旧命令隔离。
- 原有 continuous/manual_step/home_policy/home_controller/tuning_api/OLED 测试全部通过；OLED 正常启动、缺失和超时分别运行。
- `evidence/deployment-tests.log` 与 `deployment-tests-result.json`：13 项升级脚本离线测试。
- `evidence/platformio-build-final.log` 与 `platformio-build-final-result.json`：正式构建输出。
- `evidence/update-plan/app-only-plan.json`：默认离线运行生成的升级计划，`deployed: false`。
- `evidence/source-comparison.json`：与 0.3.5 比较及旧版源清单完整性核验。
- `evidence/validation-summary.json`：最终交付汇总。

保留真实失败证据：首次新增测试编译因测试字符串转换歧义和警告失败，修正测试后在旧实现上断言缺少 `manual_range_control` 失败，见 `missing-wide-regression`、`missing-wide-regression-fixed-test`。补充测试复现运动中限位缩小后写入旧轨迹目标，见 `changing-limit-regression`；修复后的全套测试见 `final-native-validation`。不以测试代码的首次编译错误冒充功能缺陷复现。

## 已准备的升级脚本

`host/deploy_manual_range.py` 只接受经过历史读回和区域外校验的精确 0.3.5 全闪存状态及本次精确镜像哈希。它沿用已审查的旧版分区解析和应用区写入实现，读取旧版证据/镜像/私有备份来重建预期状态；默认仅生成计划，不打开串口、不访问运行中的程序、不复位、不写闪存。导入旧版辅助代码时禁用字节码写入，避免修改旧版目录。

仅生成离线计划，输出目录必须尚不存在：

```powershell
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' -B 'D:\arms\outputs\firmware\servo-console-0.3.6\host\deploy_manual_range.py' --output 'D:\arms\outputs\firmware\servo-console-0.3.6\evidence\review-update-plan'
```

实际执行开关要求本次新的物理准备确认：支撑好机械臂、断开 12V、保留 USB，并知悉重启及随后接回 12V 会触发原有一次当前位置保持。脚本核对空闲状态，只用 T510/T520 做 USB 预检；核对芯片/闪存身份和完整旧镜像后，仅写 0x10000 应用区，核验读回和应用区外数据，成功才重启一次，之后验证 OLED、精确能力、授权默认关闭和 USB 零舵机写入。失败不自动重写、回滚、复位或尝试运动。

开发交付时未执行升级；后续已完成的用户批准及部署核验见本文顶部。真实五轴运动验收仍未执行。
