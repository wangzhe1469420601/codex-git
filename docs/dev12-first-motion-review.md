# dev12 普通底座首次动作入口只读复核

复核日期：2026-12-11。范围：dev10 `terminal_feedback_candidate` 与 dev12 `motion_precision_candidate` 的普通底座动作、begin/end、回复兼容性。只读取源文件及既有证据，没有连接硬件、发送命令、修改代码或运行硬件入口。唯一新增文件为本文；相机、plan 更新及测试由主 agent 负责。

**结论：允许沿用 `handeye/first_motion.py` 的既有入口，条件是主 agent 将 plan 的固件、client 路径及其 SHA-256、起始六轴位置更新到本次证据，并完成其负责的检查。无需修改动作代码。此结论仅放行入口兼容性，不代表本次运动已执行或实机验收通过。** 读取时 plan 仍绑定 dev10 和旧起点，原样执行会被检查拒绝。

固定绝对目标仍为 **2073**，速度 **22 tick/s**、加速度 **1**。当前底座 2041，位移为 **32 tick（2.8125°）**，小于原批准 34 tick；不应改成“从新起点再加 34”。原 `maximum_displacement_ticks=34` 是位移上限，保留不增加本次目标。plan 中 delta、相对角度区间及文字起点若保留旧数值，应同步反映新起点：目标接受区间仍为 [2065,2081]，相对新起点为 [2.109375°,3.515625°]。

## 具体差异与依据

路径前缀：`D:\arms\outputs\full_range_correction_20261211\`。下述 dev12 行号以 `motion_precision_candidate` 为根，dev10 以 `terminal_feedback_candidate` 为根。

| 检查项 | 复核结果与源码依据 |
|---|---|
| 普通 client 入口 | AST 对比确认 `open`、`begin`、`_acquire`、`move_axis`、`_wait_motion`、`_result`、`close`、`_selection`、`_parameters` 与 dev10 相同；`arm_absolute_client/transport.py` 字节相同。dev12 `client/control/service.py:407` 仍将普通 move_axis 参数原样发出，不调用反馈补偿入口。 |
| 固件版本 | `client/control/service.py:14` 从 `2.0.0-rc.9-dev.10` 改为 `2.0.0-rc.9-dev.12`，必须切换整个 dev12 client 来源；仅改 plan 固件字符串而沿用旧 client 不成立。 |
| 普通固件动作 | `firmware/include/controller.hpp:1028` 的 moveAxis 仍以单底座 mask=1 调用 startMotion。`startMotion:408` 清空 terminal/home/stop 运行证据；`board_compensation.hpp:31` 对非 40/2 直接返回零补偿。因此 22/1 不选静态补偿，也不启用 terminal 或 HOME 动态修正。 |
| 额外 motion | 此入口没有新增 move、HOME、返回起点、夹爪动作或重试。`service.py:378` 仍要求运动期 target_writes 相对动作前恰好 +1，普通底座运动期不允许增加 hold_writes；这不包含 begin/end 本身的 hold。 |
| begin | `_acquire` 未变，仍发送 begin 和确认字段（含既有 full_range=True），随后等 lease/manual/静止。固件 `controller.hpp:737` takeover 仍调用强制 hold 流程。dev12 新增停止位置参考及连续三帧、8 tick 残差检查；没有新增目标动作。 |
| end/close | `service.py:1150` 仍只发一次 end；close 在 begin 已尝试且 end 尚未尝试时负责清理。dev12 发动作和 end 时会将 `_stop_verified` 清为 false，避免沿用旧成功状态；`_wait_stopped:1105` 增加 stop_evidence 验证。成功返回仍为 `status="stopped"` 和 `feedback`，仅增加 `stop_evidence` 字段，兼容 first_motion。 |
| 停止前观察 | dev10 `main.cpp` 曾在普通 end/release 前采样后调用 feedback/tick；dev12 `normal_hold_dispatch.hpp:8` 改为 observeForStop。`controller.hpp:944` 撤销动态修正并只接收停止观察，不运行 startup/monitorMotion/monitorVisual/tick。这条路径没有增加补偿目标。 |
| 回复结构 | dev12 新增 `home_feedback`、`stop_evidence`；选择 HOME/stop 证据时可能省略顶层 terminal_feedback，样本可为 current_raw；历史 fault 样本可为 captured_raw。dev12 `protocol.py:342` 附近支持这些组合。first_motion 依赖的 firmware、positions、lease、stationary、fault_active、board_compensation 及 service 的 reached/stopped 结构保留。必须使用匹配的 dev12 parser。 |

## hold 参数：必须保留的实际边界

**存在比 22/1 更大的既有 hold 参数，但未发现 dev12 相对 dev10 提高参数。不能声称整个流程全程只用 22/1，或完全没有额外舵机目标写入。**

- dev10 `controller.hpp:335` 与 dev12 `controller.hpp:354` 相同：健康运动中正常停止用当前 motion_speed/motion_acceleration，即本次 **22/1**；其他 fallback hold 用 **80 tick/s、加速度 5**。
- begin 会进入强制 hold 流程；hold_mask 根据已验证且仍未变化的目标决定。可信轴可能保留原寄存器、不重写；不可信且已启用扭矩的轴可能写入当前位置 hold，使用 **80/5**，范围不保证只有底座。不能把“强制进入 hold 流程”写成“必定重写六轴”。依据 `controller.hpp:372` 的 retained/hold_mask 选择和 `:390` 的条件写入。
- 到达后 end 若满足 completedPoseStillHeld，直接保留已完成目标，不增加 hold 写入（`:311`、`:337`）；条件不满足或进入故障停止时，仍可能使用上述 fallback hold。dev12 的位置验证更严格，失败会报告停止未验证，不自动追加目标修正或重试 hold。
- 原 plan 的 hold_caveat 已披露 80/5，应保留。若主流程要求“包括 begin/end 在内任何写入都不得超过 22/1”，现有入口不满足该更严要求；本次用户描述是沿用原入口和原 caveat，dev12 没有扩大该参数边界。

## 2073 硬编码保留

项目 `handeye/first_motion.py` 的固定限制均存在：

- 第 35 行：ack 的 requested/command 均必须为 2073，offset=0、mask=1。
- 第 51 行：仅调用 `move_axis("base", 2073, speed_ticks_s=22, acceleration_raw=1, maximum_displacement_ticks=34)`。
- 第 111 行：transport 只允许一次且字段必须精确匹配 base/2073/22/1。
- 第 144 行：plan.command 必须匹配同一命令。

其 allowlist 不含 move_axis_feedback、home、home_feedback、recover 等操作。返回接受区间 [2065,2081]、其他轴最终漂移不超过 8 tick、结束后无 lease/无 fault/静止及串口关闭要求保持原样。

## 已完成的只读验证及交接值

对 `evidence/dev12-authorized-verification-01.json` 四帧分别调用 dev12 `validate_status`，**4/4 通过**；使用 `python -B`，未构造串口或控制服务。四帧均为 dev12、ready、fault_active=false、lease=false，六轴均为 `[2041,2058,2029,2153,2572,2510]`，供电为 12120/12120/12116/12116 mV。证据记录 target_writes/hold_writes/startup_attempts 增量全为 0；其中历史 fault 记录不等于当前 fault_active。

主 agent 更新 plan 应使用：

- firmware_expected：`2.0.0-rc.9-dev.12`
- service_source：`D:\arms\outputs\full_range_correction_20261211\motion_precision_candidate\client\control\service.py`
- service_source_sha256：`7e13672e872075561caa817ca2ef68ee77d44747d7e2cd2e98cf71a3199b92c6`
- expected_start_positions_ticks：`[2041,2058,2029,2153,2572,2510]`

本复核未运行主 agent 负责的测试、相机检查或执行入口，也未核验设备固件二进制与本地源文件的构建哈希对应关系；设备版本依据用户给定证据，源码差异依据本地候选目录。没有重新开展旧审计。

命令记录：内存关键词检索无命中；可选 AGENTS 路径不存在导致枚举命令返回非零；git diff --no-index 的差异退出码 1 为正常差异信号；一次 first_motion 行号检索因工作目录错误报路径不存在，已改用项目目录重新检索成功。无测试失败。

本次仅交付本文，遵守唯一可写路径限制，不写 Git 元数据、不创建 commit/push；由主 agent 与其本次 plan 改动一起纳入现有仓库管理。
