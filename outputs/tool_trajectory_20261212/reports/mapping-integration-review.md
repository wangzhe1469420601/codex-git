# 编码器映射接入独立审查与现场测量操作单

2026-12-12；只读审查 `app/measured_tool.py`、`model.py`、`tool_trajectory.py`、`drivers.follow_tool_plan`、`tool_control.py`、GUI/CLI及对应测试。仅新增本文和 `calibration/test_mapping_integration_review.py`，不改主程序、不委派、不提交、不连接设备、不恢复故障。采用 Stop That Shit skill 的范围约束，仅审查已要求的接入行为。

**最终结论：本次审查发现的5个接入缺陷均已由主任务修复，并通过独立复测。当前要求范围内没有仍能复现的阻塞缺陷。** 新增11项审查回归全部通过，原4项映射集成及6项定时轨迹测试共10项通过；服务层新增的2项真实反馈校验/停止测试也独立运行通过。以上是离线接入结论，不是编码器物理标定或实机轨迹验收；生产映射仍null，dev12 event2不得恢复。

原起点4096限制也在审查期间由主任务移除，对照测试通过。本worker始终没有修改应用或服务实现。下面保留最初失败复现和风险说明，均明确属于**修复前快照**；最终关闭依据如下。

| 项目 | 主任务修复及本次复核 |
| --- | --- |
| R1 仿真计划绕过 | MeasuredCadToolModel对已验真的mapping计算SHA，plan携带摘要；driver检查实测状态及同一摘要，timed_points对首段和每个continuation调用check_plan。反向映射的仿真计划现在在服务调用前被拒绝。摘要绑定已包含CAD哈希的映射记录，不宣称它能鉴定任意调用者伪造的数据。 |
| R2 当前反馈未验证 | driver检查当前snapshot并传递`feedback_validator=model.check_feedback`；真实service在_ready的新鲜反馈、begin后initial_targets及trajectory_begin/append、heartbeat/status响应处检查。中断/停止路径不会因相同校验再次阻塞。新鲜起点、ACK锚点和运行中偏离的2项服务测试通过，包括运行时只执行一次release并清空回调。 |
| R3 GUI自动取消 | 轮询改为检查mapping_available和info.enabled，不再因hardware模式本身取消按住。独立实际poll测试通过。 |
| R4 runtime路径优先级 | 已存在的选定路径先移除再插到sys.path首位，已加载不兼容包仍拒绝。两个独立进程测试通过。 |
| R5 元数据不一致 | 实测state与info均返回hardware_available=True，physical_trajectory_accepted仍为False。独立一致性测试通过。 |

现场测量操作单已写在本文后部；**待执行的是实物计量与物理验收，操作单本身已交付**。未知验收阈值保留空白，不用测试值填充。

## 初次发现及复现记录（均已关闭）

### R1 / P1 / 已关闭：仿真计划可进入实测硬件 driver，方向可能反转

位置：`app/drivers.py:326`，尤其载入实测模型后对输入 plan 的处理；`app/tool_trajectory.py` 检查的是tick、配对及段约束，没有验证计划的映射来源或重新验证其请求坐标。

`follow_tool_plan` 从 config 验证真实映射，但随后直接使用外部 `plan['samples_ticks']`。它没有拒绝 `angle_mapping_status='simulation_only'`，也没有把路径绑定到该实测制品及CAD哈希。`model._check_segment` 能验证可达性和区间，不能证明这些ticks实现了计划声称的工具系方向。

**已复现**：构造测试专用有效映射，让底座编码器正向对应 CAD 正向；仿真模型仍用负向。起点 `[2048,2048,2048,2048,2048,2514]`，仿真请求工具Y +2mm，得到目标 `[2044,2048,2048,2048,2048,2514]`。在实测映射下重算，Y 位移为 **−2.1753056268mm**。区间和分支检查通过，假服务实际收到 `follow_trajectory`。没有任何真实下发。

复现测试：`test_simulation_plan_cannot_be_dispatched_as_measured` 失败，期望拒绝但没有异常。

建议：计划携带当前实测制品摘要、CAD摘要和请求定义；driver拒绝仿真/不匹配计划，并对实际路径端点及请求方向重新计算验证。连续 `continuation` 每个新计划同样检查。只把输入标签改成“measured”不能作为修复依据；至少绑定本次映射并验证其数值语义。

### R2 / P1 / 已关闭：实测校验落在计划起点，未落在执行时实际反馈

位置：`app/drivers.py:338` 的 `model.check_feedback(plan['start_ticks'])`，以及候选 `client/control/service.py` 的 `_ready` 后起点容差检查。

driver校验的是计划中缓存的起点。服务新鲜反馈允许逐通道与计划差≤2tick，但不调用映射区间/实测双肩验证；运行中服务也不知道这份映射。逐通道误差合格不等于双肩和合格，也不保证实际反馈仍在已测区间。

**已复现**：计划双肩2048/2048，实测拟合和4096、容差±2；执行前实际双肩2050/2050，各自只差+2tick，实际和4100。`validate_ticks`明确拒绝，driver却仍调用假服务；当前真实服务的起点逐通道条件也不会排除此组合。另一个边界是计划tick恰在测量上限，实际反馈+1或+2即可落在未验证区间。

复现测试：`test_current_feedback_must_pass_measured_pair_before_dispatch` 失败。测试只证明driver边界缺口；真实服务允许该偏差的结论来自对其实际代码的只读检查，没有宣称完成实机验证。

建议：在与实际 `trajectory_begin` 同一控制事务的新鲜状态处验证实际位置；运行中的新鲜反馈/完成反馈也必须按照明确定义的实测有效域处理。若动态双肩误差需要与静态拟合不同的门限，应由实测及控制验收定义，不能默认为已通过。**不要把 `validate_ticks` 用到4096互补命令目标上**：它校验的是反馈拟合；命令配对和反馈关系是不同层。GUI显示不可用也不能替代CLI/服务边界的检查。

### R3 / P1 / 已关闭：GUI每次轮询都会取消实机XYZ按住

位置：`app/gui.py:420`，`self.tool_held[0]!='T' and (self.controller.mode!='mock' or not info['enabled'])`。

前面的按钮开关已允许有效实测映射，但按下后的轮询仍继承“只要不是mock就取消”的旧限制。即使连接正常、映射有效、`info.enabled=True`，下一次约100ms轮询也会调用 `cancel_tool`。这会把持续按住变成很短的起停；若设备仍在2秒预填充阶段，可能尚未移动就被取消。

复现测试：`test_gui_poll_keeps_valid_hardware_xyz_press_active` 调用真正的 `AngleWindow.poll`，只替换控件和反馈，不创建Tk窗口；`cancel_tool`被调用1次，测试失败。

建议：按实际模型可用性、健康状态、用户释放和既有取消条件判断，不再把非mock本身当取消原因；保留失去有效反馈或发生故障后的停止。

### R4 / P2 / 已关闭：运行时路径已在sys.path时，选择器可能导入错误版本

位置：`app/drivers.py:19` 的 `_runtime`。

已有 `control`/`arm_absolute_client` 被导入时，不同来源会被拒绝，这是有效保护。但两个目录都进入 `sys.path` 而包尚未导入时，`if path not in sys.path` 不会把选定目录移到最前。复现顺序 `_runtime(TOOL_RUNTIME)` → `_runtime('legacy-dev9')` → `_runtime(TOOL_RUNTIME)` 后，首次 `import control.service` 实际从旧 `angle_control_20261211/runtime` 加载。

复现测试：`test_runtime_selection_honors_requested_path_before_imports` 在独立子进程失败，输出实际旧版本文件路径。已导入旧包后切换会正确拒绝的对照测试通过。当前正常工厂通常紧接着导入，因此该问题不是每次连接都会发生，但全局路径受宿主/测试环境影响时选择契约不成立。

建议：在导入前把选定目录规范化并明确置于优先位置，处理另一个runtime路径；完成导入后核对实际包/模块来源。继续拒绝已装载不兼容包的进程切换；不要清空全局模块表强行混装。

### R5 / P2 / 已关闭：state和info对同一实测模型给出矛盾硬件标识

位置：`app/measured_tool.py:50`、`:55`。

`info()`返回 `hardware_available=True`，`plan()`也改为True；`_state()`继承CAD仿真state，只覆盖映射状态和轨迹验收字段，仍返回 `hardware_available=False`。因此同一个model的state是“measured_encoder_ticks + measured_absolute_mapping + hardware_available=False”，info却为True。`tool_info()`主要合并state，GUI又单独设置enabled=True，报告消费者无法用这些字段一致判断。

复现测试：`test_state_and_info_agree_about_measured_availability` 失败，实际 `False != True`。

建议：统一明确定义“映射有效”“可以申请控制”“设备已连接”“已完成物理轨迹验收”的字段；让state/info/plan的同义字段一致。`physical_trajectory_accepted=False`应保留，不能为修复元数据而改成已验收。固定CAD几何仍为名义值，映射通过不等于所有轴心/连杆尺寸已实测。

## 已核对通过的边界与仍有限制的覆盖

- `model.validate_config`识别明确runtime与identity，实测映射对象被深拷贝；null为默认值，非对象被拒绝。记录的完整证据验证发生在实测模型构造时。
- CLI `tool-move --driver hardware` 在构造controller之前拒绝null和synthetic映射；两项独立测试通过。默认生产 `tool-trajectory.json` 映射为null。原 `ToolFrameModel` 放宽数值层状态本身没有让null配置获得硬件放行。
- 目标超出实测区间会在首次服务调用之前拒绝。实测shoulder反馈和4090不妨碍规划生成合法4096互补**命令**；把该命令当成已测反馈再次调用 `check_feedback` 会按预期拒绝。这两层不能混淆。
- 原服务严格要求起点和4096的问题在审查期间已修复。最新真实服务接受非规范起点通过输入形状阶段，并从实际初始反馈重验后续段速率；本次对照测试只验证服务不再因起点和直接拒绝，不宣称整条实机轨迹通过。
- `tool_control._tool_model`在hardware分支载入实测模型，mock分支仍仿真。`tool_press`延续已排队端点规划，按钮释放走既有stop；R3阻断的是GUI持续状态。`_tool_feedback`仍有旧4096±20通用检查，不能替代严格实测反馈检查（R2）。
- `timed_points`逐段校验整数、夹爪不变、命令互补、起终连续性、速度与时长，并在首点前检查首个完整规划段。没有用阻塞move_pose循环冒充轨迹。修复后每段额外检查映射状态和摘要（R1）。
- 主集成4测试使用肩和恰好4096、与仿真符号相同的测试映射和宽松假服务，因此覆盖不到R1/R2以及此前的实测非规范起点问题。

## 运行的验证

1. 起初默认Python及相机venv缺少pytest，命令均以 `No module named pytest`失败；没有安装依赖。后找到现有 `D:/codex/可视化多模型协作界面搭建/.venv/Scripts/python.exe`。
2. 使用该环境在 `outputs/angle_control_20261211` 运行 `-B -m pytest -p no:cacheprovider tests/test_measured_tool_integration.py tests/test_timed_tool_trajectory.py -q`：**10 passed**（4+6）。
3. 使用默认Python在工作树根运行 `python -B -m unittest discover -s outputs/tool_trajectory_20261212/calibration -p test_mapping_integration_review.py -v`：初版**9项，4通过、5失败**；补CLI测试后**11项，6通过、5失败**，失败均对应R1–R5。主任务修复后同一11项**全部通过，0失败**。不是把失败改为xfail或删掉；保留了同一组期望行为断言。整个测试未创建硬件连接或可见GUI窗口。
4. 一次读文件时重复拼接了相对目录，另一次指定了不存在的tests/conftest.py；均已改读实际路径。一次rg命令误带PowerShell专属参数报错，随后使用合法rg参数完成了现有pytest环境定位。这些读取失败不作为验收证据。

5. 主任务修复后再运行上述原集成/定时测试，仍为**10 passed**。随后独立运行真实服务的 `test_calibrated_feedback_validator_runs_before_begin_and_on_ack_anchor` 和 `test_calibrated_feedback_rejection_during_run_still_allows_stop`，**2项全部通过**。前者包含before/ACK两个子案例，后者验证运行中反馈拒绝仍能停止；不把子案例重复计成额外测试。

本轮最终直接运行通过的测试为11+10+2=**23项**。修复前的9项和11项运行用于失败复现，不累加成额外唯一测试。只允许本文和calibration测试的本轮权限下，没有改应用实现，也没有扩大到固件修复。

## 现场测量操作单（等待故障处置，当前不可执行）

**当前前置状态**：主任务保存的 `reports/board-preflight-001.json`，时间 `2026-12-12T13:33:03.469228+08:00`，记录dev12仍为 `fault/stalled`、event2，静止、有扭矩、无租约，串口已关闭；只有hello/status/status、0运动、0恢复。该文件是主任务新鲜预检的保存证据，不是本审查重新查询的状态。**没有恢复授权；本表不授权recover、HOME、刷机或继续肘反向尝试。**主执行者完成另行授权的故障处置并取得新鲜合格状态后，才可另行启用本表。

| 项目 | 执行要求/记录栏 |
| --- | --- |
| 执行者及设备状态 | 唯一控制者：____；固件/配置/映射/CAD哈希：____；新鲜fault=false、stationary=true及控制权交接：____ |
| 方向 | 指令记作“编码器tick增加/减少”，不要预先叫CAD正/负。base的CAD正向为绕+B.Z右手；肩/肘/腕为各自随上游变换后的+Y右手。实际测到哪边转，逐次记录。 |
| 动作范围 | 每段目标变化≤22tick；每个轴目标保持在本批起点±22tick；逐轴批次最多4次动作。22tick≈1.93359375°。夹爪固定本批实际值，不擅自回HOME开度。 |
| 速度/加速度 | ≤12tick/s；若界面单位deg/s，12tick/s=**1.0546875deg/s**；acceleration_raw=**1**。不得沿用候选配置默认40tick/s、acc2。 |
| 采集顺序 | 基线训练点A → 净空允许方向≤22tick的训练点B → 两者之间的独立留出C；必要且获准时再回本批起点记录重复性。无需走到CAD零位，不自动HOME。 |
| 起点记录 | 六路反馈tick：____；父/子件角度原始读数：____；测量时刻/静止窗口：____；夹具与标记固定确认：____。每个姿态独立capture_id，三张图不算三个姿态。 |
| 停止 | 松开即请求既有priority stop并核验停稳/保持；有故障、超范围、反馈过期、异常肩差、板/夹具滑动或现场异常立即停止。停止后不自动重试、反向补偿、恢复或回HOME。实际停止位置必须记录，目标22tick不保证实物恰好走22tick。 |
| 现场停止设施 | 当前确实可用的停止方式及操作者：____；确认支持/净空/线缆：____。不可把未知版本GUI按钮当成已验证硬件急停。 |
| 未知验收门限 | 角度总不确定度上限：____deg；fit/holdout残差上限：____deg；最小有效tick跨度：____；静态肩和残差：____tick；动态肩容差（若需要）：____；静止/反馈新鲜度/等待超时：____。未填、无依据时不进行测量放行；不使用测试夹具阈值。 |

**物理基准与每姿态必须读出的量**：

| 关节 | 独立基准与实际读数 |
| --- | --- |
| base / ID11 | 底座固定件上有方向的非对称CAD基准，确定+B.X和+B.Z；旋转子件相对于固定基准的带符号方位角，以及同窗口ID11。水平绕竖轴方位不能只靠倾角仪。 |
| shoulder / ID12、13 | 父件基准、肩→肘上臂基准线或已量测安装偏角的表面；带符号肩角、两路实际tick。CAD上臂并非严格竖直，名义向量约[X=30.002399267,Z=236.815132922]mm。 |
| elbow / ID14 | 同时测上臂和前臂的带符号方向角；取父子相对角减STEP父子名义角，记录ID14及两路肩反馈，避免把肩漂移算进肘角。 |
| wrist / ID15 | 前臂与G固定本体基准的带符号相对角，减STEP名义角并记录ID15。不要把活动夹指或安装关系未知的板面当成G。 |

每个绝对基准注明对应STEP特征、名义角、仪器/夹具偏角、原始读数和不确定度；源记录保存SHA256并与六路实际反馈配对。`reference_delta_deg`可由当前安全姿态求得，无须到零。至少两个独立训练姿态确定方向和截距，另留一个独立姿态验证；若≤22tick的角差不能超过测量不确定度，不增加未经授权的幅度，也不放宽门限伪造通过。

测量通过后仍需主任务进行独立TCP方向/位移验证；它与本表的关节角计量和离线测试是三个不同验收结果。

## 审查结束时来源快照

下列哈希对应最终修复后复核版本；R1–R5中的行号用于定位最初缺陷，新增代码可能使行号偏移。

| 文件 | SHA256 |
| --- | --- |
| `outputs/angle_control_20261211/app/measured_tool.py` | `20a6152553e7b3bf1f5ba0ca9c9c42a1326bab9ff5c6ee04e6e0074603d86854` |
| `outputs/angle_control_20261211/app/model.py` | `bfe8e01b033f3d632292bcc5be40c074822c6767bbe02aa52786c68af81c244b` |
| `outputs/angle_control_20261211/app/tool_trajectory.py` | `0366e66321976be8d17704a36bc70467b5cea83b65a3facee09563214b99e285` |
| `outputs/angle_control_20261211/app/drivers.py` | `026db44ac065dc1cebc937073075f482008e99bb47151f9a009d7a6540a89acc` |
| `outputs/angle_control_20261211/app/tool_control.py` | `147ab2179948881de4e07e75f9c59135de1bbf79593ba2cb60d10ca39d8e06f6` |
| `outputs/angle_control_20261211/app/gui.py` | `cac9ce5239fc21d90b9985786106ea096ae75f38e82eceb67525725393d85bf3` |
| `outputs/angle_control_20261211/app/cli.py` | `d67371572cd508aba809e6d2b84d6e6c35fa810ad34ac55d6617bf7882b28d3d` |
| `outputs/angle_control_20261211/tests/test_measured_tool_integration.py` | `e8d4b6b26f143764b06c7d5ed82493a2b02f3c8ece643515e6874bbbbbf375d9` |
| `outputs/tool_trajectory_20261212/client/control/service.py` | `32a866a1b3c36316c1f6b9dbb5eb15e9242395a6da8e8b2925eb4e90f29a37d0` |
| `outputs/tool_trajectory_20261212/client/tests/test_trajectory_service.py` | `25c4a1b38851f3617f2f6bdd78bf9e642578d5bac3eaa8a06d0fdd9b1d802996` |
| `outputs/tool_trajectory_20261212/reports/board-preflight-001.json` | `7512375099e232409fe05853cfe6f624d4e53e9a918dfeffde0993cc2ec90161` |
