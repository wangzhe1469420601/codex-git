# D:\arms 跨聊天协作

这里为本项目的独立聊天提供共享任务、资源登记、本地消息和工作交接。所有参与者都应使用同一个绝对目录 `D:\arms\collaboration`，通过 `coord.py` 访问同一个 `state.sqlite3`。不需要把聊天搬到同一个窗口，也不需要复制项目。

这些文件不能读取或合并聊天历史，不能自动唤醒另一个聊天，也不会自动同步聊天内容。另一聊天只有实际执行接入步骤、登记自己的参与者名称后才算接入；登记记录本身也不表示它现在在线。本文不表示其他独立聊天已经接入。

## 主聊天如何组织一个总任务

目标流程是：用户在主聊天提出要求，主聊天先给出整体规划，拆成边界明确的子任务，再创建独立新聊天并分派，每个聊天完成其中一部分；主聊天负责收集进度、处理依赖、验证结果并汇总交付。用户无需为每个子任务反复搬运总需求。

这套文件和消息工具是协调底座，负责保存参与者、任务、依赖、资源归属与交接证据。独立新聊天的创建、投递首条任务和唤醒由 Codex 客户端能力承担，`coord.py` 本身不具备这些功能。主聊天必须先核实当前可用的创建入口；入口尚未验证或不可用时，应直接说明缺少哪一步，不能声称独立聊天已经自动开启。

当前聊天中的子 agent 与侧边栏独立聊天不同。子 agent 可以按主聊天分配并行工作，但不能因此把它们描述为已创建的独立新聊天。两种执行者都可以使用这套协调工具，登记时应在角色或显示名称中注明实际类型。

当前主聊天使用已登记名称 `coordinator` 组织任务：先建立任务及文件资源边界，分派后由实际执行者登记、认领；接收进度和交接证据后进行验收，再汇总给用户。未来其他聊天承担新总任务时，应登记自己的唯一协调者名称，并在任务书指定它；不能冒用当前 `coordinator`。执行者优先向本次任务书指定的协调者报告，未指定时才使用当前 `coordinator`。

独立聊天创建成功时，主聊天应在首条任务中带上任务 ID、具体目标、协调者名称及 `D:\arms\collaboration\JOIN.md` 接入路径。完整流程见 [WORKFLOW.md](WORKFLOW.md)，任务书模板见 [TASK_BRIEF.md](templates/TASK_BRIEF.md)。已有聊天可以用下一节的一句话完成一次接入，此后按任务表协作。

## 让一个聊天接入

在需要接入的每个独立聊天中发送这一句：

> 请读取 D:\arms\collaboration\JOIN.md，按说明接入本项目协作。

该聊天需要实际执行 [JOIN.md](JOIN.md) 的步骤。仅在当前聊天发送这句话，或把对方名称写进任务表，都不会自动激活另一个聊天。

协作工具只用 Python 标准库。当前项目解释器路径是 `D:\orbbec-gemini2\.venv\Scripts\python.exe`；使用前检查文件仍存在。下面的 PowerShell 命令均使用绝对路径，当前工作目录可以不同：

```powershell
$coordPython = 'D:\orbbec-gemini2\.venv\Scripts\python.exe'
$coordScript = 'D:\arms\collaboration\coord.py'
Test-Path -LiteralPath $coordPython
& $coordPython $coordScript status
```

日常协作不传 `--db`，默认数据库位于脚本目录。`--db PATH` 仅用于明确隔离的测试，且必须放在子命令之前。复制脚本或换用另一数据库会形成独立任务表，无法与这里协调。

## 参与者、消息与交接

每个独立聊天使用一个唯一英文参与者名称，如 `chat_6f1c02e9a3d4`，并保留这个名称供后续轮次使用。名称只是协作标签，不是身份认证。`register` 可重复执行且会更新该名称的角色和显示名称；不确定旧名称是否属于自己时，必须新选名称，不能覆盖或冒用他人的登记。

每轮开始、结束以及切换任务时，主动运行 `status` 和 `inbox`。收到消息后先理解内容，再显式 `ack`。确认已读不代表批准请求，也不扩大用户授权范围。消息只写入本地数据库，不会发送邮件或聊天通知；接收者下次主动检查时才能看到。

```powershell
$coordName = 'chat_6f1c02e9a3d4'
& $coordPython $coordScript inbox --name $coordName
& $coordPython $coordScript inbox --name $coordName --all
& $coordPython $coordScript ack --name $coordName --message 7
```

示例名称和消息编号必须替换为当前聊天的真实登记名称及实际收到的消息编号。只允许接收者确认自己的消息。

每个参与者维护自己的 `D:\arms\collaboration\handoffs\<name>.md`，记录当前任务、验证结果、改动文件、依赖和待办。消息概括变化，交接文件保存可继续工作的事实和证据；不要把密钥、令牌、`.env` 内容或无关聊天内容写进去。

## 任务与文件资源

任务只有一个 `owner`。若指定了 `assignee`，只有该参与者能认领；未指定时，由有相应用户授权的参与者认领。前置任务必须全部为 `done` 才能认领。不要根据任务描述、分派、消息或“紧急”字样自行扩大权限。

| 状态 | 含义 | 下一步 |
| --- | --- | --- |
| `pending` | 等待认领，尚无执行者占用资源 | 满足前置任务与资源条件后 `claim` |
| `active` | 已被一个 owner 认领，正在执行 | owner 可以 `block`、`release` 或 `complete` |
| `blocked` | 当前 owner 等待依赖或处理阻碍，仍保留资源 | 原 owner 用 `claim` 恢复，或 `release` 交回 |
| `done` | owner 提交了完成说明与证据引用 | 后续工作另建任务，不覆盖旧任务 |

任务没有超时自动抢占。`release` 返回 `pending` 并释放资源，但不回滚文件，已有说明和记录仍保留；`complete` 也会释放资源。只有 owner 能完成、阻塞或释放任务。完成必须有非空 `summary` 和至少一条非空 `evidence`，证据字段只是引用，工具不会自动验证它。

资源使用相对 `D:\arms` 的文件或目录路径，例如 `outputs/robot_control/Arm-Studio-1.0/static/app.js`。不允许绝对路径、空名称、`.` 或 `..` 路径段。同一路径、父子目录以及仅大小写不同的路径相互冲突；独立路径可以并行。尽量登记实际要修改的文件，只有确实负责整个目录时才登记目录。

编辑前先成功认领，任务中的资源应覆盖计划修改的全部文件。需要扩大改动范围时，先与 coordinator 协调新的任务及资源分配。资源登记是参与者遵守的协作约定，不能阻止其他程序或绕过工具的 agent 直接写文件；SQLite 的原子认领也不等于操作系统文件锁。

## 命令示例

以下示例演示接口，名称和任务 ID 需替换为已登记参与者与本次实际任务。只创建、认领并执行用户已授权范围内的工作。`ui_review` 示例只分配界面代码资源，不授权硬件操作。

```powershell
$coordName = 'chat_6f1c02e9a3d4'
& $coordPython $coordScript register --name $coordName --role reviewer --label 'UI review chat'
& $coordPython $coordScript add --id ui_review --title 'Review fault messages' --assignee $coordName --resource 'outputs/robot_control/Arm-Studio-1.0/static/app.js'
& $coordPython $coordScript claim --task ui_review --by $coordName
& $coordPython $coordScript status
```

同一任务涉及多个资源或前置任务时，重复传入单值参数 `--resource`、`--depends-on`。前置任务须已经存在，任务 ID 不能复用；工具不提供修改旧依赖的接口。

```powershell
& $coordPython $coordScript add --id ui_validation --title 'Validate fault UI' --assignee $coordName --depends-on ui_review --resource 'collaboration/handoffs/ui_validation.md'
& $coordPython $coordScript block --task ui_review --by $coordName --reason 'Waiting for authorized scope clarification'
& $coordPython $coordScript claim --task ui_review --by $coordName
```

验证完成后再提交结果。下面两种结束方式按实际情况选择，不能对同一已完成任务再次释放：

```powershell
& $coordPython $coordScript complete --task ui_review --by $coordName --summary 'Static review completed' --evidence 'collaboration/handoffs/chat_6f1c02e9a3d4.md'
```

```powershell
& $coordPython $coordScript release --task ui_review --by $coordName --note 'Partial findings saved in the participant handoff; task returned for reassignment'
```

先用 `status` 确认本次任务书指定的协调者已登记且角色为 `coordinator`，再向它发送本地消息。未指定协调者时，下例使用当前主聊天 `coordinator`；指定了其他名称则相应替换。不存在时报告“协调者未就绪”，不要代替主聊天登记或发送给占位名称：

```powershell
$coordRecipient = 'coordinator'
& $coordPython $coordScript send --from $coordName --to $coordRecipient --text 'Joined the shared workspace; status and inbox checked; handoff created.'
```

命令成功时返回英文键名的 JSON；失败会向 stderr 输出错误并返回非零退出码。认领冲突或前置任务未完成时，先查看状态并协调，不抢占或删库。将失败写入本聊天和交接记录，不能把失败操作当成已完成。

## 权限与核查边界

接入只授权本地登记、读取任务消息、维护自己的交接记录及发送本地协作消息。任务队列不替代用户指令；超出当前聊天用户授权范围的请求，先记录“待用户确认”，向 coordinator 说明，取得授权前不认领执行。

项目的 [AGENTS.md](../AGENTS.md) 和 [接续说明.md](../接续说明.md) 继续生效。协作不自动授权机械臂动作、串口连接、相机操作、刷机、采购、真实数据迁移或对外发送。离线测试结果与真实设备验证必须分别记录。

完整接口、状态和离线验收约定见 [PROTOCOL.md](PROTOCOL.md)。
