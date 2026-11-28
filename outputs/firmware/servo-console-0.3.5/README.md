# 0.3.5：按住持续控制与停止保护

2026-11-28已在用户明确批准、支撑机械臂并断开12V保留USB后完成一次应用区升级。读回、区域外字节一致和OLED/USB零舵机写入核验通过。用户接回12V后，只读确认ready、静止、扭矩全开，bus_writes稳定为2（启动当前位置保持）。证据在evidence/deployment-usb-approved-20261128/。未执行主动运动验收，旧底盘不动问题仍未被证实解决。下方构建与部署准备记录保留；旧批准已消费，不可重复执行升级。

任务为 `hold-20261128-firmware`，参与者为 `hold_fw_20261128`，协调者为 `hold_coord_20261128`。共享接口依据 `D:\arms\collaboration\plans\hold-20261128.md`。

## 代码与协议

- `firmware/include/continuous_control.h` 实现持续运动、反馈检查、停止、超时和故障处理；`controller.h` 接入状态与调度。
- `control_api.h` 版本为 `roarm-servo-console-0.3.5`，新增 T530/T531/T532，保留原身份检查、单次消费的 token 和未知字段拒绝。回复为 T5301/T5311/T5321。
- T530：`axis` 0～4，`direction` ±1，`speed` 20～100 tick/s，`expected` 实测主舵机位置，`confirm="workspace_clear"`，并带现有 req/session/token。只在 ready、已保持、健康、静止、目标与反馈相符时接受；不清除故障。接受本身不立即写目标，随后由固件调度推进。
- T531：仅 req/session/token，续期已经活动且未过期的持续动作。迟到、重复或旧身份请求不能恢复已停止动作。T510/T520 不续期持续动作。
- T532：仅 req/session/token。活动时重新读取反馈，将选中轴的实测位置一次同步写为保持目标，再读回核验；肩部两只舵机使用各自实测位置，在同一报文中写入。非活动时幂等，不读写舵机，也不清除故障。
- T510 增加 `manual_continuous=true`、`continuous_watchdog_ms=500`、`continuous_max_speed_ticks_s=100`；状态增加 `continuous_active`、`continuous_axis`、`continuous_direction`、`continuous_reason`。
- OLED 保留，标题更新到 0.3.5。T511 固定只读参数查询保留，运动时拒绝。串口解析和真实 setup/loop 源文件与 0.3.4 相同。

## 运动与停止规则

目标以请求速度随时间推进，不等待每个微小目标到位；调度间隔为 20 ms，实际总线耗时会影响频率。底盘符号、肩部反向跟随和五轴映射与 T522 相同。每次目标更新仍只写选中轴。

原单步上限仍为 ±10 tick，到位容差仍为 4 tick，所有持续目标保持在 **原保持起点 ±32 tick** 及舵机本身有效范围内。停止、看门狗和边界处理都不重设 origin。肩部共同允许行程由两只舵机各自剩余范围中较小者决定。

看门狗在缺少 T531 达到 500 ms 时触发；API 解析前、持续调度读反馈前后及写入核验后都会检查。停止后迟到心跳不能复活运动。普通 T523 停止活动持续动作并设为 paused；显式 T528 仍保留原来经过确认的紧急释放语义。普通停止不写扭矩寄存器，不发送 T=0，不回零，不自动回位或重试。

边界成功必须看到每只选中舵机实际向请求方向移动，且进入原 4 tick 容差并静止；目标到达边界本身不算成功。连续 1000 ms 有目标偏差但没有正向反馈进展，锁存 `continuous_stall_no_retry`；边界目标发出后 5000 ms 仍未稳定，锁存 `continuous_arrival_timeout_no_retry`。故障不会被迟到的 T530/T531/T523/T532 清掉。

开始所依赖的反馈和停止使用的选中轴反馈最大年龄为 100 ms。停止时先读取其他轴，再读取选中轴，以减少停止位置的年龄。若肩部出现不同步等健康故障，但选中舵机身份/模式/扭矩/位置反馈仍可用且处于范围内，仍尝试一次实测位置停止，并保留故障锁定。若反馈缺失、校验错误、过旧、模式错误、位置越界或停止写入/读回失败，则锁存故障，停止推进，不猜新目标，不重试，不释放扭矩；此时不能声称物理停止已确认，已写入舵机的最后目标可能仍存在。

正常 `continuous_reason` 为 `continuous_stopped`、`continuous_paused`、`continuous_watchdog`、`continuous_boundary`；故障另有具体原因。实际串口延迟、制动距离、舵机行为和 500 ms 触发后的物理停止时间没有实机测量，不能把离线时钟测试当作硬件制动保证。

## 离线证据

- `evidence/offline-validation/report.json`：6 个 C++17 测试程序编译通过，8 次运行通过，使用 `-Wall -Wextra -Werror`。覆盖持续控制、原单步、回位策略/控制、T511、OLED 正常启动/缺屏/超时。
- `evidence/continuous-final-extra/`：最后新增“边界位置已到、运动标志不消失”的超时测试，与全部持续控制场景一同通过。
- 持续测试包括五轴×双向×两档速度的 20 种组合、原始起点与肩部跟随范围、速度映射、松开时实测位置、重复停止、T523、看门狗、millis 溢出、读取中跨过期限、非法参数和旧身份、堵转、反向运动、未选轴偏移、目标篡改、缺失/损坏/迟缓反馈及写入失败不重试。
- `evidence/deployment-tests.log`：13 项 Python 离线升级检查通过；默认路径禁止串口和真实工作台访问；模拟升级验证应用区外完整性、单次写入和失败不复位、不重刷。
- `evidence/platformio-build.log`：ESP32 构建通过。RAM 29,820 / 327,680 字节，Flash 程序 337,757 / 1,310,720 字节。
- `evidence/source-diff.patch` 和 `evidence/source-comparison.json`：相对实际 0.3.4 的源码差异与哈希。
- `evidence/validation-summary.json` 汇总当前交付证据，`artifacts/manifest.json` 固定镜像信息。

失败证据保留在 `initial-failing-test`、`fault-reason-regression`、`shoulder-stop-regression`、`stale-feedback-regression`。它们分别证明缺少持续能力、迟到请求覆盖故障原因、肩部不同步时遗漏实测停止，以及慢反馈未经年龄检查的问题。`first-implementation`、`continuous-first-run`、`continuous-second-run` 还保留了一处测试缩进警告、浮点测试数据被重新序列化成整数、以及 499 ms 测试未计入总线 2 ms 等待的中间失败；均已修正，未隐去失败记录。

可复现的离线命令：

```powershell
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' 'D:\arms\outputs\firmware\servo-console-0.3.5\tests\run_offline.py' --label reviewer-check
& 'D:\orbbec-gemini2\.venv\Scripts\python.exe' -m unittest discover -s 'D:\arms\outputs\firmware\servo-console-0.3.5\tests' -p 'test_deploy_continuous.py' -v
Set-Location 'D:\arms\outputs\firmware\servo-console-0.3.5\firmware'
& 'D:\arms\references\calibration_project\work\firmware-venv\Scripts\python.exe' -m platformio run
```

## 镜像与后续升级准备

候选镜像：`artifacts/roarm-servo-console-0.3.5.bin`，338,128 字节。

SHA-256：`7617177fb561001816b3b71ccca1de683e325879a15ffc2dbb680535b2b75b7b`。

`host/deploy_continuous.py` 默认只生成离线计划；本次仅运行了默认计划路径。它读取保留的部署证据和镜像链，重建已经验证的 0.3.4 当前闪存，再计算新应用覆盖范围。依赖工作区内 0.3.4、0.3.3 和更早保留的固件工具/证据，不能只复制单个脚本视为完整部署包。

已经生成的具体计划为 `evidence/update-plan/app-only-plan.json`：写入偏移 `0x10000`，覆盖 339,968 字节；bootloader、分区表、NVS、OTA 选择和文件系统均不写入。不包含固件之外的伺服动作或 PID/死区参数写入。

未来实际执行需由协调者审阅并取得用户对本次升级及物理准备的明确确认。脚本保留物理支撑、断开 12V、保留 USB 和重启/接回电源后既有一次保持行为的显式执行门槛；还校验已登记 USB 设备、芯片与闪存身份、当前完整镜像、应用读回和应用区外数据。复位后只读验证 0.3.5 精确能力、等待供电状态、零舵机写入和 OLED 帧。失败不重刷、不自动回滚或再次复位。私有整片备份只在日后获准真实执行时创建，本次没有复制或导出私有整片备份。

后续由协调者整合桌面 1.0.5 并安排独立的实机停止、超时和动作验收。本目录的离线通过不代表已部署或实机故障已解决。
