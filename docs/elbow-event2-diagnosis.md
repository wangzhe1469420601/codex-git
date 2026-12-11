# 肘关节事件 2：只读诊断

日期：2026-12-12。范围：只读已保存实机证据和 dev12 源码；唯一写入为本文。未访问串口、相机、HTTP 控制或硬件，未修改 D:/arms，未执行 recover、重试、提高速度、commit 或 push。

## 结论

**没有发现此次驱动目标发错、轴映射错误或编码器运动方向相反的证据。** 当前故障是事件 2、ID14 肘关节：实测起点 2190，要求 2160，故障捕获位置 2188，目标寄存器明确读回 2160。请求、板端 command_target 和寄存器目标一致，补偿为 0。编码器向目标方向减少 2 tick 后长期未继续接近，在仍差 28 tick 时触发 stalled。

随后是另一个阶段：故障停止把肘保持目标设为故障时位置 2188，实测位置升至 2195，最终相对保持目标 +7 tick，停止验证通过、无 lease。不能把故障前的 +28 tick 定位残差与停止后的 +7 tick 位移合并成一个“负向运动反了”的结论。

本次数据能确定目标送达和未跟随到位；**不能确定未跟随的物理根因**。负载、摩擦/回差、内部控制参数与低速响应等仍只是候选，不能据此断言提高速度或加补偿一定有效。本轮不提出自动恢复或改速动作。

## 证据身份与状态

- 当前事件只取 `evidence/calibration-20261212/fault-after-sample010.json` 的 **`fault_event.event_id=2`、`fault_event.evidence`**。
- 其中 `reason=stalled`、`axis_index=3`、`id=14`、`at_ms=13730296`；捕获供电 `12092 mV`。
- 同一文件的 `status.fault` 仍是旧 ID12、`at_ms=302766` 的历史首故障，不能用于解释此次肘故障。`controller.hpp:250` 的 `latchFault()` 每次向事件环形表写入新证据，而第 267 行仅在 `!fault.present` 时写入首故障，解释了两者为什么不同。
- 文件 `observed_at=2026-12-12T01:41:59.740890+08:00`，`control_commands_sent=0`、`port_closed=true`；这是主任务保存的只读查询结果，不是本诊断新采集。
- 保存的后续状态：`state=fault`、`fault_active=true`、`fault_event_id=2`、`recoverable=true`、`stationary=true`、`reached=false`、`lease=false`、全部 torque=true、`stop_evidence.verified=true`。`recoverable=true` 是软件允许独立申请恢复，不代表已经消除物理故障。
- 后续状态主板供电 12128 mV，与故障捕获时的 12092 mV 是不同时间的读数；不混用。

## 请求、寄存器及轨迹

`sample-010/motion.json` 记录一次普通 `move_axis`：`axis=elbow,target=2160,speed=22,acceleration=1`；`motion_attempts=1`。`requested_mask=8`，只对应索引 3 / ID14，非全轴运动。`full_range=true` 是 begin 确认字段，不表示所有轴一起移动。

| 项目 | 核对值 | 解释 |
| --- | --- | --- |
| 初始编码器位置 | 2190 | 本次故障 evidence.initial[3] |
| 上次保持目标 | 2183 | sample-007 正向到达后的目标；实测停在 2190，+7 tick |
| 本次请求 / command_target | 2160 / 2160 | 无目标翻转、无额外补偿 |
| 本次目标寄存器 | 2160 | 当前事件完整 samples 中 ID14.goal_position，valid=true、error=0 |
| 故障捕获位置 | 2188 | 相对起点 -2 tick，方向与请求一致 |
| 故障前剩余误差 | 2188−2160=+28 tick | 超出到位容差 8 tick |
| 故障停止目标 | 2188 | 取故障时已读位置，不再执行失败目标 2160 |
| 停止验证位置 | 2195 | 相对停止目标 +7 tick，停止后偏移与故障前误差分开 |

按编码器 4096 tick/圈换算：请求 -30 tick = -2.63671875°，故障前观察到 -2 tick = -0.17578125°，故障前残差 +28 tick = +2.4609375°，停止阶段 +7 tick = +0.615234375°。这些是编码器角度换算，不是已测量的末端运动或连杆挠曲。

从目标寄存器看，本次是从旧目标 2183 改到 2160，即寄存器目标减少 23 tick；从实际起点 2190 看，请求位移为 -30 tick。两者差异来自此前 +7 tick 的保持误差，不是程序把 -30 指令改错。

ID14 故障样本：`valid=true,error=0,position=2188,goal_position=2160,speed=0,moving=false,torque=true,voltage_mv=12000,load=232,current=26,at_ms=13730289`。compact raw 为 `[140,8,0,0,232,0,120,32,0,0,0,112,8,26,0]`，其中位置字节对应 2188，raw 的 11/12 字节数值也为 2160。**目标寄存器判断以完整样本的 goal_position 为准**：`bus_protocol.hpp:40` 明确从寄存器 42/43 解码；compact raw 从地址 56 开始，不能把 raw[11:13] 当作直接导出的 42/43 寄存器地址。该紧凑字段的数值一致只能作为补充，不能替代完整事件字段及源码的目标验收路径。

`load=232`、`current=26` 是这里的原始/解码量，不能擅自称为 N·m、N、A 或堵转阈值。样本有效和 error=0 表明读数通过当前协议检查、未报告舵机错误，不表示机械运动已经正常。

保存的主机反馈片段（仅列与结论相关的帧；at_ms 为肘样本时间）：

| 主机 elapsed_s | 肘 sample.at_ms | 位置 | 状态 / 解释 |
| --- | --- | --- | --- |
| 3.3643 | — | — | 发出唯一 move_axis(2160,22,1) |
| 3.9656 | 13726671 | 2190 | target_writes 已 9→10，但立即 reply 中反馈仍可来自写入前的缓存；不能据此断言目标未送达 |
| 4.5608 | 13727268 | 2188 | 新反馈，随后连续多帧位置相同 |
| 5.1381 / 5.7148 / 6.3099 / 6.8867 | 13727843 / 13728420 / 13729017 / 13729592 | 2188 | 平台期 |
| 7.4639 | 13730169 | 2188 | 仍未到 2160 |
| — | 13730296（事件时刻） | 2188 | 捕获 stalled 事件 2，ID14 样本时刻为 13730289 |
| 7.9500 | 13730766 | 2195 | 已 stopping，hold_writes 1→2，heartbeat 被 no_lease 拒绝 |
| 8.4391 | 13731252 | 2195 | fault，停止证据随后显示 verified=true |
| 10.4448 | — | — | closed，stop_verified=true |

第一条保存的 2188 样本到故障事件相隔 3028 ms；主机中间帧不是固件全部采样，不能精确重建最早的 advance_at，但可见平台期与固件 3000 ms 小位移停滞门槛一致。

`sample-007` 是此前肘正向 2153→2183，实测 2190、容差内通过；其后改变过 wrist 和 base。它与本次负向失败呈现方向差异，但姿态/负载方向也不同，不能据一次对比认定纯方向性故障或据此拟合通用补偿。

## 源码能解释的控制行为

本节源码根目录为 `D:/arms/outputs/full_range_correction_20261211/motion_precision_candidate`，本轮全部只读。

1. **轴与方向正确。** `controller.hpp:1036` 的 `moveAxis()` 用 `index=axis<2?axis:axis+1`，elbow 对应 index 3，mask=8；`startMotion():461` 从实测位置初始化，并计算 `direction=(goal>initial)-(goal<initial)`，本次为 -1。总线 `bus_protocol.hpp:18` 发送绝对目标，speed 是幅值，运动方向由目标相对当前位置决定，不需要把 speed 设为负数。`2188<2190` 与该方向一致。
2. **22/1 的 none 补偿符合规则。** `board_compensation.hpp:29` 初始化空选择；第 31 行 `if(speed!=40 || acceleration!=2)return nullptr`。所以本次 source_mode=none、六轴 offset=0、rule=null 是预期结果，并非凭此认定补偿丢失。不能把仅为 40/2 定义的表项套到 22/1，也不能为启用补偿自行改速。事件中的 terminal_feedback 未启用，trim_count=0；这是普通 move_axis，不是 move_axis_feedback 的 40/2 闭环修正路径。
3. **stalled 与当前观测一致。** `controller.hpp:637` 按 -1 方向累计进展；小位移条件为 position/probe、总距离≤64、残差≤32。本次总距离 30、残差 28 符合，任意新最佳 1 tick 接近都可刷新 advance_at（progress_margin=0）。第 677–697 行规定仍超 8 tick 且距新最佳进展超过 3000 ms 时失败；单独 elbow 没有其他仍在前进的轴可提供 grace。不是一概使用 1500 ms，也不是“必须一次走 3 tick 才算任何进展”。精确内部计时点未记录，不能声称已逐步重放固件内部计时。
4. **no_lease 是故障后的结果。** `fail():399` 先捕获事件，再撤销 lease/pending_lease，随后执行故障停止。因此 sample-010 顶层 error=no_lease 不代表 move 没被执行；证据已显示一次 target write 和随后事件 2。故障原因取事件 stalled，而不是把后续 heartbeat 拒绝当成原始运动原因。
5. **停止改变目标，解释两阶段差异。** `stop():352` 在 from_fault=true 时选 `hold_speed=80,hold_acceleration=5`。本次 release_motion_mask=8，ID14 被指定改写为当时位置 2188；其他可信保持目标保留。`hold_writes` 仅增加一次。之后 `stop_evidence.goal/reference_goal=[2144,2055,2034,2188,2664,2510]`，最终 positions=`[2137,2059,2029,2195,2663,2510]`，残差 `[-7,4,-5,7,-1,0]`，三帧稳定验证通过。目标改变与速度参数属于故障停止策略；不能仅凭它们就断言 +7 tick 偏移一定由速度切换或某个具体机械因素导致。

本次 sample-010 还保存了 begin 的旧残差一致性异常，但后来已取得 manual/lease 并发出唯一运动目标，目标到达寄存器后才发生 stalled。因此当前证据不足以把肘停滞归因于之前的 begin 证据序列化问题；两件事应分开处理。

## 目前不能确定的因果

- 无证据支持“2160 发成其他值”“ID14 写到错误轴”“22 必须为负数”“补偿反向推了肘”。本次目标有效读回，方向也一致。
- 12092 mV 主板捕获值及 ID14 的 12000 mV 样本，没有给出该时刻明显欠压证据；离散采样不能排除未捕获的瞬态压降、供电动态或线缆问题。也不能凭这些数值就认定供电一定是根因或完全无关。
- 有效、无错误、开启扭矩且静止在目标外，可描述为舵机/机构在本次条件下未跟随到位；不等于已证实卡死、负载超限、摩擦过大、齿隙、内部 PID/deadband、低速力矩不足或硬件损坏。
- +28 tick 明显超出主控 8 tick 到位门槛，不能解释为主控“已经认为到位”；舵机内部定位控制和主控容差是不同层次。
- 停止阶段 +7 tick 与之前正向保持 +7 tick 数值相同，但样本少、目标和姿态不同，不能据此给出固定 +7/-7 通用补偿，也不能用停止后的误差训练故障前运动补偿。
- 暂无同姿态、多方向、重复对照和独立机械检查，不能认定提高 speed/acceleration、延长超时或启用补偿会解决问题。当前停止与无 lease 状态不自动授权这些动作。

## 若以后独立授权 recover，其实际含义

**recover 不重放失败的 2160、不自动 HOME，也不是保证把六个目标全部写成当前编码器位置的“零运动”操作。它重新验证保持，优先保留仍可信的已验证目标；必要时才对相应轴写入当时位置。**

- 客户端 `client/control/service.py:229` 的 recover 要求明确 `expected_fault_event_id`，先检查最新状态 fault/quiet/no lease/recoverable，再取该事件证据并复查事件未变，才发出 recover。此处是将来授权后的约束，不是本轮调用或授权。事件绑定主要由客户端检查，不能省略这些检查直接把裸 recover 理解成固件按 event_id 原子恢复。
- 固件 `controller.hpp:991` 的 recover 调用 `takeover()`。第 737–747 行核对确认、健康、静止、可恢复条件后，清除 stop_hold_latched，设置 pending_lease，再执行 `stop(...,force_hold=true)`；没有调用 startMotion 或 HOME。
- `unchangedHoldMask():320` 检查已保存 safe_hold_mask、寄存器目标是否仍等于 safe_hold_goal、moving=false、speed 绝对值≤3。符合的轴由 `stop():383` 保留原 safe_hold_goal/reference；不符合且满足写入条件的轴才取本次反馈 position（第 377–384 行）。
- 当前保存证据显示六轴保持目标已通过验证，ID14 的安全保持目标是 **2188**，实际位置 **2195**，差 7 tick。如果授权后的新鲜反馈和内部可信状态均未变化，预计会保留 2188；不能保证改成 2195。其余轴同理预计保留 `[2144,2055,2034,2188,2664,2510]`。
- 在全部可信目标仍一致、motion_mask=0 的情况下，hold_mask 可为 0，第 391 行直接标记 stop_write_ok，不发新的目标写入，但仍等待新的稳定反馈验证。**force_hold=true 表示强制经过保持验证路径，不等于必然强写六轴。** 是否确实零新增写入必须由未来操作前后计数验证，当前仅做源码条件分析。
- 如果需要写入，recover 走非 normal_release 分支，参数为 **80 tick/s、acceleration_raw=5**；80 tick/s 约 7.03125°/s，是寄存器配置幅值，不是保证的实际速度，5 不是已知的 degree/s²。这与普通动作授权的 22/1 不同，应在将来独立恢复说明中明确，不默认为延用 22/1。
- 新停止验证达到健康、目标一致、容差内和独立三稳定帧后，`controller.hpp:920–931` 保存可信目标、清除活动故障并授予 lease，进入 Manual。旧事件证据仍保留。恢复成功只代表保持/接管通过，不代表负向定位问题修复，更不自动授权重试 2160。
- 重新建立保持仍可能出现有限位置调整；本次已有 2188→2195 的停止阶段位移，不能向用户承诺恢复绝对不动。后续操作以新的现场状态为准，不把本文件记录当成实时状态。

## 本轮核验记录与指纹

已执行只读 JSON 检查：事件 ID=2 / 关节 ID14、旧 status.fault 为 ID12；完整目标字段及 raw 数值；残差 28、停止残差 7；stop_verified、无 lease；请求/反馈时间序列及写入计数。检查通过。未运行控制器、未加载服务对象、未打开设备；没有进行物理因果实验，也没有运行原生固件复现测试。

本轮检索输出有两次因打印了嵌套历史事件而被截断，随后改为只提取必要字段，完整核对了本文引用的事件身份、轨迹和源码段；未用被截断部分推断未见事实。

| 文件 | SHA-256 |
| --- | --- |
| `evidence/calibration-20261212/fault-after-sample010.json` | `4558d93153d75da942a85857599e269ed4825e2ce9b11debd4bfcd653c10f472` |
| `evidence/calibration-20261212/sample-010/motion.json` | `49dc27b1e6b6e2f3bbb48f16d87f11ca14f62c338b13fd15128a2cf088224a3b` |
| `evidence/calibration-20261212/sample-007/motion.json` | `3d670636f0a4bdc6159e5945e549b413b3c3adc510f2b2bdb1c4d0c4cebf9bf9` |
| 源码 `firmware/include/controller.hpp` | `94bce5ebf01612623fff11a875f0d3f87193b3a9299368cd8290bf9eebd6be25` |
| 源码 `firmware/include/board_compensation.hpp` | `a07f1c16fd6ffe0889f8f4fdfd2d63454f71ac7138c23d16d62d61189017c1db` |
| 源码 `client/control/service.py` | `7e13672e872075561caa817ca2ef68ee77d44747d7e2cd2e98cf71a3199b92c6` |

唯一新增文件：`docs/elbow-event2-diagnosis.md`。原 FK 交付保持未改；其他 agent 的现有工作区改动未触碰。按本次要求不 commit/push。
