# 眼在手外标定：首步 base 运动只读审查

审查日期：2026-12-11。交付对象：主 agent。范围：只读现有源代码及已保存证据，仅新增本文；没有打开串口、访问硬件或 HTTP 控制，没有执行 CLI、运动、恢复或测试，没有修改 `D:\arms`，没有递归分派。Git 提交及同步由主 agent 随项目整合处理。

## 结论

**候选 dev10 客户端的 `UnifiedControlService.move_axis` 可以表达本次参数，但目前只能形成待确认方案，不能据此宣布可以直接执行。** 普通 `move_axis` 在速度 22 tick/s、`acceleration_raw=1` 下不启用板端静态补偿，也不启用动态末端修正；本次预计 base 请求目标与驱动目标均为 2073。`feedback_control.py` 使用另一条 `move_axis_feedback` 路径，固定 40/2，可能增加 32 tick 驱动偏移，不适合本次方案。

最重要的限制是：`begin` 是可能写保持目标的控制操作；`end` 只有满足已验证保持条件才不再写目标；接管及异常停止的保持命令可能使用 80 tick/s、加速度原始值 5。当前代码不提供“全程实测位移严格不超过 34 tick”或“全过程所有写入均为 22/1”的保证。若用户要求这两项硬约束，现有入口不满足，不能用本方案直接执行。

## 1. 独立审查计划与主计划对照

本次依次核对：版本常量及握手检查 → 普通/动态运动的实际目标写入 → 接管、停止及故障路径 → 现有 CLI 的离线计划能力。主 agent 提出单次 base +34 tick、22/1、无回零、无重试，并负责反馈采集及整合；本审查支持普通绝对运动作为候选，但要求把保持写入、停止参数和实际位移保证缺口纳入用户确认。本文不负责反馈模块或新增执行工具。

用户已确认 ChArUco 板 7×5、方格 25 mm、标记 18 mm，板安装末端、camera/base 固定、12V 接通。这些确认不等于已授权运动；仍由主 agent 在说明本次具体动作和停止行为后取得运动确认。

## 2. 保存的只读证据与版本匹配

证据：`../evidence/robot-readonly-powered-01.json`，记录时间 `2026-12-11T20:10:18.442593+08:00`。本次只是读取该文件，没有刷新实机状态。

- `firmware=2.0.0-rc.9-dev.10`，`state=ready`，`fault_active=false`、`lease=false`，停稳且扭矩开启。
- IDs `[11,12,13,14,15,1]`，实测 ticks `[2039,2032,2057,2137,2568,2510]`，status 电压 12096 mV。
- `counter_delta` 中 `target_writes / hold_writes / startup_attempts` 均为 0；`control_commands_sent=0`、`port_closed=true`。累计 `target_writes=1` 不等于此次只读采集写了目标。
- `fault` 对象保存历史 `absolute_limit` 事件，不能因对象非空就说当前故障；本证据当前故障判定为 `fault_active=false`。
- 保存的 status 没有顶层 `capabilities`、`board_compensation`、当前驱动目标等完整字段。历史 fault 内的补偿信息不能冒充当前补偿身份。该摘要不足以独立通过完整服务的前置检查或证明当前驱动目标。

路径缩写：

- `C = D:\arms\outputs\full_range_correction_20261211\terminal_feedback_candidate\client`
- `F = D:\arms\outputs\full_range_correction_20261211\terminal_feedback_candidate\firmware`
- `V11 = D:\arms\outputs\full_range_correction_20261211\terminal_feedback_dev11\client`
- `A = D:\arms\outputs\angle_control_20261211`

| 入口 | 源码核验 | 结论 |
| --- | --- | --- |
| `C/control/service.py:14,146` | `FIRMWARE=2.0.0-rc.9-dev.10`；`_health` 严格比较版本及能力、补偿表会话一致性 | 与保存的 dev10 版本匹配；仍须执行前取得完整新鲜反馈 |
| `F/include/controller.hpp:17` | `VERSION=2.0.0-rc.9-dev.10` | 与候选客户端一致；没有据此证明运行中的二进制与磁盘源码逐字节一致 |
| `V11/control/service.py:14,146` | `FIRMWARE=2.0.0-rc.9-dev.11`，严格版本检查 | 不适用于 dev10；README 中的 dev10 文案不能改变代码行为 |
| `C/arm_absolute_client/home.py:15` | `FIRMWARE=2.0.0-rc.9-dev.9` | 该模块不是本次入口；不调用 HOME |
| `A/app/model.py:20`、`A/runtime/control/service.py` | 角度应用绑定 dev9；CLI 的 `move-axis` 会创建控制器 | 不应拿旧角度 CLI 直接操作 dev10；其 `--speed` 是度/秒，不是 tick/s |

## 3. 拟确认的正常动作与范围

| 项目 | 拟定值 / 解释 |
| --- | --- |
| 控制接口 | `C/control/service.py:405` 的 `move_axis`，不是 `move_axis_feedback`、`press`、`move_pose` 或 HOME |
| 运动轴 | `base`，ID11，索引 0 |
| 起点依据 | 保存证据为 2039；执行前及 begin 完成后需再次核对，不能拿旧快照代替新起点 |
| 请求目标 | 2073，编码器正向 +34 tick = +2.98828125° |
| 正常运动速度 | 22 tick/s = 1.93359375°/s；这是命令速度，不是实测速度上界认证 |
| 加速度 | `acceleration_raw=1`，寄存器单位，不能写成 1°/s² |
| 请求目标区间 | 从 2039 到 2073；不承诺真实轨迹严格局限此区间 |
| 正常驱动目标 | 预计等于 2073、offset=0、`source_mode=none` |
| 其余轴 | 不发送肩、肘、腕或夹爪的新运动目标；参考实测 `[2032,2057,2137,2568,2510]`。接管/停止可能写当前位置保持，且保持不是零漂移保证 |
| 动作数量 | 一次普通绝对 base 目标；无回零、无返回 2039、无自动补偿追加、无自动重试或恢复 |
| 主机位移前置检查 | 候选 API 可指定 `maximum_displacement_ticks=34`；只在派发前检查目标与当时 base 反馈差值，既不锁定起点恰为 2039，也不限制全过程真实位移 |
| 到位标准 | base 与 2073 相差不超过 8 tick（0.703125°）且停稳，服务检查至少 3 组各舵机采样时间均更新的反馈 |

理想匀速时间 `34/22≈1.545 s`，不包含加减速、通信、接管、停稳和验证。base 到位容差可接受实测 2065–2081；相对旧起点最大可能达到 +42 tick = 3.69140625°。这是到位判据范围，仍不是完整运动或异常停止的机械包络。

建议主 agent 采用的确认措辞：

> 拟只让底座 ID11 从核对后的 2039 正向转到 2073，目标变化约 2.99°，正常指令速度约 1.93°/秒，加速度寄存器值 1；其他关节与夹爪保持，不回零、不返回起点。接管和停止可能写当前位置保持；正常在途停止沿用 22/1，接管或异常停止可能使用 80/5。到位允许约 ±0.70°，现有软件不保证实际轨迹严格限制在 2.99°内。请现场确认板、线缆及机械臂运动空间足够，并准备物理停止手段；确认后才执行单次动作。

此段只是供主 agent 使用的说明草稿；本文及本次任务都不是运动许可。若现场要求不超过 3°的实际运动硬边界，应先解决控制能力与边界的差异，不能把 34 tick 的目标差当成满足了硬边界。

## 4. 请求目标到实际 drive 的链路

1. `C/control/service.py:405–443` 校验参数、租约和实际反馈，将 base 目标设为 2073，发送 `op=move_axis, axis=base, target=2073, speed=22, acceleration=1`，不附带 `compensation_ticks`。主机补偿参数被明确拒绝。
2. `F/include/protocol.hpp:289–295` 分派到 `moveAxis`；`F/include/controller.hpp:887–909` 生成当前反馈向量并仅改 base，mask 为 `0x01`。
3. `startMotion`（`controller.hpp:382–450`）先清空 `terminal_feedback`，再选择静态补偿。`F/include/board_compensation.hpp` 的 `selectBoardCompensation` 在 `speed!=40 || acceleration!=2` 时直接返回默认零偏移；因此 22/1 下无静态补偿。表中 base 目标只有 1779、1907、2035，也没有 2073。
4. `hw.targets` 只按 `0x01` 写 ID11，speed=22、acceleration=1；普通 motion 的目标写计数应仅增加 1。其余轴的数组值只是状态表示，不表示本次普通 move 对所有舵机写目标。
5. 服务 `_selection`（343–359）读取板端实际 `command_targets`，`_wait_motion`（361–403）检查选择不变、目标写计数、无意外保持写、非运动轴漂移及到位。它允许合法静态补偿模式，不能单靠该通用校验替代本次应有的 offset=0/drive=2073 审核。

对比：`C/feedback_control.py:67–82` 固定 40/2，计划标明 `dynamic_drive_extra_ticks=32`、`actual_motion_limit_guaranteed=false`。`move_axis_feedback` 同样强制 40/2。对正向目标 2073，驱动目标理论上可到 2105，即相对 2039 为 +66 tick≈5.8008°；此路径不符合本次范围。

## 5. begin / end / stop 的写入与停止能力

**begin 不只是在主机取得锁。** 服务 `_acquire`（235–287）发送 `begin` 和四个确认字段，包括 `full_range=True`。固件 `takeover`（638–648）强制进入保持验证，清除停止闩锁，再 `stop(..., force_hold=true)`。`stop`（317–371）可能向不能复用已验证保持目标的舵机写当时实测位置；若所有目标仍可信，也可能没有新写入。单凭保存的 `hold_writes=0` 无法提前确定会写哪些轴或写几次。

接管时通常没有活动 motion，保持命令参数为 80 tick/s、acceleration=5（约 7.03125°/s 的命令速度）。目标是实测当前位置，但可能替换已有带载保持目标并产生微小位置变化；不能宣称其他轴绝不移动。`full_range=True` 是现有协议接管要求，不代表用户批准了全范围运动；本次动作授权仍须局限于单个 base 目标。

**end 可能不写，也可能写保持。** `service.py:910–962` 最多尝试一次 `end`，再观察停止；`close` 在已尝试 begin、未尝试 end 时负责调用 end。固件 `controller.hpp:300–328` 若确认已完成姿态、所有保持目标可信且新鲜健康，可直接释放租约，不回起点；条件不满足则走保持路径。正常运动中调用 end/release 时，保持写沿用该 motion 的速度/加速度 22/1；已经无 motion 而仍需重写，或因故障停止时，使用 80/5。

`service.stop()`（847–875）先设置中断标志，可由另一线程触发，不排队等待运动操作锁；有租约时发送 `release` 保留租约，随后 `end` 才释放。它仍需等待正在进行的串口 I/O 锁，并非独立硬件急停。`F/src/main.cpp:118–158` 对正常在途 release/end 还会先尝试一帧新反馈；失败时只尝试一次可用保持，不伪造新鲜反馈、不自动重试。

`_wait_stopped`（877–898）要求至少 3 组新反馈、停稳及租约状态正确，并检查相对进入观察时位置漂移不超过 8 tick。默认观察期限 3 s。如果超时、断线、保持失败或漂移，必须报告停止未验证并交现场处理，不能用“串口已关闭”替代“机械臂已停住”。停止位置锚点是在收到停止回复后建立，不是用户按下停止瞬间的位置。

## 6. 超时、卡住与重试行为

| 位置 | 源码行为及本次含义 |
| --- | --- |
| 服务获取控制 | 默认 5 s；超时失败，没有自动 begin/recover 重试 |
| 服务运动观察 | 默认 130 s，可构造服务时设更短；不是预计动作时间，也不是板端本次 deadline |
| 板端 motion deadline | `max(6000, floor(max_displacement*2000/speed)+4000)`，上限 120000 ms。本次若实际起点恰为 2039，得到 7090 ms；这是进入反馈检查时判定超时的阈值，不是物理停止完成的时间保证 |
| 卡住检测 | 常规 1500 ms 无更好残差即 `stalled`；本次短位置动作进入 residual≤32 tick 后使用 3000 ms。初始 residual=34 时仍属常规条件，不是从开始一律 3 s |
| 租约失联 | `LEASE_MS=900`；超过阈值进入故障保持；正常服务心跳间隔默认 0.15 s |
| 反馈/目标接收 | `FRESH_MS=250`；目标寄存器接收需反馈验证；失效会故障停止 |
| 板端停止确认 | `STOP_MS=2500`；仍不能确认则 `stop_unverified` |
| 传输 | `SerialTransport` 默认单次事务 0.75 s；具体 feedback CLI 显式改为 0.65 s。发送不完整、回复超时均不重发 |

出处：`controller.hpp:20–21,439,511–537,577–599,833–847`；`service.py:43–60,289–301,361–403`；`C/arm_absolute_client/transport.py`。

服务普通 `move_axis` 失败后只释放 Python 操作锁，不自行调用 stop/end；调用者必须保证异常路径及时执行 `end/close`。如果调用者忽略异常却让心跳线程继续运行，不能把 900 ms 租约 watchdog 当成可靠的立即停止路径。服务和传输没有自动重试目标或自动恢复；固件普通路径也不启用动态末端追加。故障保持是停止动作，仍可能写目标，不能与“无额外写入”混同。

## 7. 现有 CLI 能否产出离线计划

候选 `C` 下检出的独立命令行入口是 `feedback_control.py`。源码表明默认不带 `--execute` 时只调用 `make_plan` 并输出 JSON，不打开串口；但输出固定为 `move_axis_feedback`、40/2，不能作为本次 22/1 的批准计划。CLI 没有速度/加速度参数，手改生成的 JSON 也不能改变其 execute 路径固定使用的服务默认参数。

`C/arm_absolute_client/runner.py:29–49` 已有纯函数 `plan(axis, target, speed, acceleration)`，可以表达 `base, 2073, 22, 1` 的离线普通绝对运动计划；该文件没有命令行入口。它的 `execute` 是较旧的独立执行器，不具有服务同等的 dev10 严格版本和补偿选择检查，不建议因为 plan 可用就改用其 execute。

因此结论为：**已有纯离线计划函数可复用，但已核验的现成 CLI 不能直接生成并执行完全符合本次条件的方案。** 后续主 agent 如需执行，应使用明确绑定 dev10 的普通服务入口，并在其负责的整合阶段落实一次性调用、异常关闭和证据记录。本次未写包装器、未运行该函数或 CLI、未生成额外计划文件。

## 8. 主 agent 执行前仍需完成的事项

1. 向用户说明正常动作及保持/停止的参数差异，取得本次单次运动与现场净空、物理停止准备的明确确认。此前接通 12V 的确认不能代替此确认。
2. 使用主 agent 负责的只读采集取得完整新鲜反馈，核对版本、补偿身份、能力、租约、全部位置/扭矩/健康和有效限位；保存快照已过时或起点改变时重新计算并报告，不能自动把新的起点套入原来的 +34 tick 承诺。
3. begin 后再次核对是否发生保持写、位置是否漂移、是否仍满足动作条件；如不符合，不派发 base 目标。采用完整调用生命周期，使主机异常及时进入一次 end/close，不重试、不自动恢复。
4. 收到 move 确认时保存 requested/drive、offset、mask、写计数及反馈。预期 base requested=drive=2073、offset=0、mask=1、terminal correction 不活动；其他轴无新运动目标。发现不符只能停止并报告，不能追发修正。
5. 到位及 end 后分别检查多帧实测位置、停稳、租约释放、故障状态及关闭结果。现有服务允许非运动轴相对运动前漂移最多 20 tick（约 1.76°）才报错，且 end 的停止观察不自动复核最终 base 仍在 2073±8 内；主 agent 应将最终六轴位置与本次目标一并审查，不能只看 `reached`。
6. 本次代码阅读只说明控制逻辑；没有验证载板后的真实响应、碰撞空间、停止距离、固件二进制对应关系或本次实机动作。首步完成也不是完成眼在手外标定，仍需几何/FK与时间配对有效的多姿态采样和独立验证。

## 9. 本次验证与交付状态

逐段核对了版本常量、协议分派、补偿选择、运动写 mask、接管/停止和超时路径，并按源码人工复算 tick/角度及板端 deadline。没有运行硬件、应用 CLI、测试或构建。新增文件限定为本文；源项目及反馈采集模块均未改动。本文由主 agent 复核后纳入当前项目统一提交和远端同步。
