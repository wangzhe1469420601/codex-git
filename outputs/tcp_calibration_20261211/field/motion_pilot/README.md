# 首批小角度采样适配器

本目录仅离线实现和测试，未访问 COM3、未枚举设备、未启动相机、未恢复、未运动。当前已知实机是 dev12 fault/stalled/event2 ID14；2137/2059/2029/2195/2663/2510 只作故障证据，不是未来批次起点。dev13 未刷写。

直接复用手眼工程 commit `eb3fb2a` 的 `handeye.acquisition.capture_stationary`，保留相机 SDK 子进程方案；不调用该模块硬编码 22/1、30/34 tick 的 motion 入口。新增运动入口只调用成熟控制服务的普通 `move_axis(..., speed_ticks_s=12, acceleration_raw=1, maximum_displacement_ticks=22)`。

## 运行 plan：只读文件，无设备构造

```powershell
$pilot = 'D:/arms-worktrees/tcp-01a26545/outputs/tcp_calibration_20261211/field/motion_pilot'
$python = 'D:/orbbec-gemini2/.venv/Scripts/python.exe'
Set-Location $pilot
& $python -B -m pilot --snapshot 'D:/codex/机械臂/eye_to_hand_20261211/evidence/calibration-20261212/fault-after-sample010.json'
```

当前故障记录输出 `status=blocked`、`origin_ticks=null`、空动作与缺失条件，退出码 2。这是预期阻断，不会创建健康文件。实跑输出保存在 `evidence/current-fault-plan.json`。

恢复由已授权的硬件执行者另行完成后，主 agent 提供新鲜健康 snapshot 文件（5 秒内）和明确的绝对 tick 动作列表，再运行：

```powershell
& $python -B -m pilot plan --snapshot '<fresh-healthy-snapshot.json>' --actions '<explicit-actions.json>' --batch-id '<new-batch-id>'
```

plan 仅向 stdout 打印 JSON；由主 agent 保存完整 `status=planned` 包装或其中的 `plan`。没有默认方向、默认目标、恢复或起点移动。计划文件本身不等于现场授权。`synthetic` 必须显式提供 bool：`true` 仅用于测试计划，`false` 才可进入真实执行入口；缺失、null、数字和字符串均 blocked，不默认认定实测。新鲜 snapshot 契约：

```text
{
  "recorded_at_unix_ns": <真实采集结束的 Unix ns 整数>,
  "source": <真实采集记录路径/定位说明>,
  "synthetic": false,
  "state": <控制客户端严格协议的完整原始 status>
}
```

动作文件为 1–4 个 `{"axis":"base|shoulder|elbow|wrist","target_ticks":<绝对整数tick>}` 的数组。禁止 T/gripper。肩部自动以 `slave=4096-master` 配对，主从两者都检查单段与累计范围。动作是显式规划的目标，不依据 fault 姿态填充。首关节可按父任务选择腕部或底座；是否允许后续非平行轴由主 agent 根据前段真实结果决定。

## 主 agent 接口契约

| 入口 | 输入和行为 |
|---|---|
| `planning.build_plan(snapshot, actions, batch_id=...)` | 只读来源与 snapshot；校验身份/HOME/cap/源哈希/健康；冻结原点和全部目标。 |
| `planning.bounded_target(state, scope, axis, target)` | 同时检查当下起点、单段 ≤22、相对冻结原点 ±22、硬件限位和肩部配对。重新读反馈不能重置原点。 |
| `runner.reserve_action(plan, index)` | 固定写入本目录 `runs/<batch_id>/`；原子保留动作目录；动作已消费不能重试；后段要求前段完整成功结果。 |
| `runner.run_action(service, plan, index, output, expected_start, readiness=..., supervisor=..., cancelled=...)` | 一次调用只执行一段：静止前样本、一次 begin、一次目标、end、静止后样本、close。依赖可注入以离线回放。 |
| `device.build_device_service(...)` | 真实入口，只有显式 execute 调用；核对既有应用释放状态、USB、源哈希，构造同一串口持有者。此次没有调用。 |
| `sampling.capture_stationary(...)` | 借用同一已打开服务，等待至少 0.5 秒稳定新反馈，再直接调用原 acquisition 采样。不二次打开底层串口。 |

当前接口的“最多一次 begin/一次目标”以单段执行调用为单位。一个固定批次最多四段，主 agent 可以在一次已授权批次内顺序调用，无须再次询问用户。每段自动核对实际起点相对前段样本偏差 ≤2 tick；实际目标与当前起点仍须满足单段 ≤22。反向动作必须预先列入计划；结束/失败不会回原点。任何段失败、断开、采样失败或账本未完整落盘，均不自动重试或继续下一段。

## 现场准备和监督

一份真实准备记录覆盖整个 `batch_id + plan_sha256`，没有 `action_index` 审批字段。内容包含 `observer`、`synthetic:false`、真实 `observed_at_unix_ns`、现场记录规定的 `valid_until_unix_ns`。`checks` 的键是 `workspace_clear`、`physical_stop_ready`、`rigid_mount`、`cable_clearance`、`camera_base_fixed`、`single_executor`、`no_upgrade`、`path_clear`。每个键提供：

```text
confirmed: 由真实记录提供的布尔值
detail: 观察结论
source_file: 真实证据的绝对路径
source_sha256: 对应文件 SHA256
source_locator: 消息/行号/时间片定位
```

适配器只读并验证这些值及来源字节，不会自动生成 true，不把已有 `board.json` 的 `rigid_mount_confirmed:false` 改成 true。真实性仍由主 agent 核对原始现场来源；哈希只证明引用文件未改变。

默认使用可实际操作的 **Ctrl+C / stop-file 取消，加既有反馈、故障、范围和 8.5 秒 watchdog**，不要求实时视觉文件或未实现的生产者。运动前后由既有静止采样检测标识板；任一窗口丢板或检测失败，本段失败且不能继续下一段。默认流程不提供、不宣称运动中视觉闭环。批次现场准备仍只用一次真实来源记录，程序逐段自动复核，不逐段审批。

`--supervision` 是可选参数。仅在主 agent 已有实际生产者并显式提供时，才读取 `plan_sha256`、`source`、`synthetic:false`、`observed_at_unix_ns`、`board_visible:true`、`path_clear:true`、`stop_requested:false`，继续严格要求最近 250 ms 的真实观察。显式文件缺失、过期、内容不符或丢板均失败，不静默退回默认模式。本包不生成假视觉状态，也不启动另一个相机 SDK；生产者与静止采样占用协调由唯一执行者负责。未提供该参数时，`FileSupervisor(None, stop_file, plan)` 只检查停止文件。

## 执行入口（只交付，未运行）

```powershell
& $python -B -m pilot execute --execute --plan '<saved-plan.json>' --action-index 0 --readiness '<batch-readiness.json>' --stop-file '<operator-stop.flag>'
```

后续段使用同一 plan、readiness、stop-file 路径和递增 index；可选视觉状态也可整批复用，不新增用户审批。需要文件停止时，在另一终端对该实际路径执行 `New-Item -ItemType File -Path '<operator-stop.flag>'`，或直接在执行终端按 Ctrl+C。CLI 不自动运行全部段，不以之前的授权自动恢复 fault。`--execute` 是操作模式开关，不是交互审批。

唯一底层动作是普通 12/1 `move_axis`；没有 `move_axis_feedback`、40/2、recover、home、自动回起点。既有 begin/fallback hold 可能使用 **80 tick/s、acc=5**，沿用控制服务逻辑；**12/1 只约束本批普通运动命令**。停止不解除扭矩，不发送 T=0。

每段从目标派发前开始计时，8.5 秒发起 end，为现有 1.2 秒串口事务留出余量，目标是单段观察不超过 10 秒；停止确认/释放/文件收尾单独计时。Windows 调度与物理停止不是硬实时保证；现场必须继续保留原有物理停止方式。目标到达可早于期限结束，遇故障、范围/方向异常、监督失败立即停止。cleanup 不受普通健康/取消门禁阻挡，失败会保留错误；不会因为 cleanup 失败而重发 begin/目标/end。

dev12 的唯一特殊处理原样复用 `transient_begin_reply`：仅当 begin 报 `Stop residual disagrees with captured reference` 且原始 ACK 是指定 dev12、ok、stopping、无 fault、stop_evidence active/unverified/stable_frames=0 时，读取一次正常严格解析的 status。其他 ProtocolError 原样失败，不接受坏 ACK，不重发 begin。

## 交付证据和数学输入

每段 `result.json` 保存计划原始六轴目标、冻结原点、实际运动起点、实际终点、前后静止窗口原始反馈、相机输出、检测结果、实际 delta ticks、控制事件、停止证据、源哈希关联以及清理错误。`before/after/stationary-sample.json` 保存 RGBD 相机清缓冲与接收时间；原始 `frame-*.npz` 由成熟采样器保存。

`axis` 数学应使用同一对前后采样中的 `positions_ticks` 与检测的 `T_cam_target`，不要用命令目标代替实测 ticks。`fk_verified=false` 保留；单轴几何辨识不依赖已验证 FK，不接入原 handeye.add_sample 的 FK 认证流程。同步含义是同主机的持续静止窗口覆盖清缓冲和帧接收，不宣称设备曝光时钟已映射。新增接口只建立轴辨识采样输入，不宣布 TCP/手眼已标定。

板端 `feedback_age_ms≤250` 继续检查；它不是主机串口往返时间。主机单次请求沿用成熟 acquisition 的 **≤2 秒**约束，保留主机时间顺序、舵机样本时间前进、漂移≤2 tick、无 lease、窗口内无写入及帧窗口包含关系。取消错误的 250 ms 主机请求/反馈间隙门槛，不新增间隙硬阈值；每份采样结果的 `sampling_timing` 分别记录 `max_request_latency_ns`、`max_feedback_completion_gap_ns`、`max_between_requests_gap_ns`。静止前窗仍要求至少四条新反馈和 0.5 秒跨度，现有前窗等待上限调为 8.5 秒以容纳四次最多 2 秒的请求及轮询等待。

真实 `sample-001` 有16条反馈，主机记录总跨度7.9390048秒，最长请求0.4630771秒，相邻完成时间最大间隙0.5281009秒。八个既有成功样本中最长请求0.4830855秒、最大完成间隙0.5555677秒。这里的间隙是已观测采样分辨率，不代表间隙内获得连续测量。逐样本来源哈希和数值见 `evidence/sampling-latency-replay.json`。

上游采样器通过借用会话的 `close()` 释放采样视图；最终底层串口由 run_action 关闭。样本中的 `borrowed_session_closed` 和 `port_closed` 分开记录，不能把借用视图结束误当底层设备已释放。

## 离线验证

```powershell
& $python -B -m unittest discover -s tests -v
```

先得到两个范围漏洞的真实失败测试（`evidence/red-bounds.log`），随后修复。第一次全套运行中一个肩部测试算术案例错误，已修正，原失败记录保留。最终结果见 `evidence/green-tests.log`。全部健康测试状态只在测试内存/自动清理的测试临时目录中合成，未交付健康现场 snapshot。

主 agent 接入复审修正见 `evidence/integration-fixes-red.log`、`evidence/provenance-red.log` 和 `evidence/integration-fixes-green.log`：先复现无视觉文件不可运行、真实采样被250 ms误拒绝、synthetic缺失被当成实测，再运行新增回归与受影响套件。首轮25项原有证据保留，不把未重跑项目说成这轮重新验证。`write_json` 显式固定 LF，来源镜像函数和上游采集协议保持原样。

源代码 SHA256、复用函数、上游 commit 和本机用户项目许可证说明见 `SOURCES.json`。未发现这两个包装器单独的开源许可证；本次按用户授权作本机内部复用，不擅自赋予新许可证。依赖保留各自许可证。

所有新增文本使用 UTF-8、LF。本目录处于现有 worktree 的 `task/tcp-01a26545` 分支，按此次任务要求不 commit、不 push，交由主 agent 整合。未写本目录之外的交付物或协作数据库。
