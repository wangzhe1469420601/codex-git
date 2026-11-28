# 接入 D:\arms 项目协作

本文件供独立聊天中的 agent 执行。用户在那个聊天中发送下面一句，即表示要求该聊天完成这里的本地接入步骤：

> 请读取 D:\arms\collaboration\JOIN.md，按说明接入本项目协作。

只有那个聊天实际执行后才会接入。本文不会自动唤醒聊天、读取聊天历史或同步聊天内容；不要声称其他聊天已经接入或在线。

项目的目标流程是由主聊天接收用户总要求、规划和拆分任务，创建独立新聊天分别执行，再收集进度、验收并汇总。你负责主聊天分配且在用户授权范围内的那部分工作，通过任务表和交接文件提供结果。独立新聊天创建成功后，主聊天可以在首条任务中直接要求读取本文件；上面的一句话也适用于已有聊天的一次接入，不要求用户为每个任务重复转述需求。

本文件与 `coord.py` 不负责创建聊天。当前聊天的子 agent 也不是侧边栏独立聊天；登记和汇报时注明自己的实际类型，不能借登记声称某个独立聊天已经被创建。

## 1. 读取当前规则并检查工具

依次读取以下文件，以当前用户指令为准，不把历史说明当成新的操作授权：

1. `D:\arms\AGENTS.md`
2. `D:\arms\接续说明.md`
3. `D:\arms\collaboration\README.md`

检查解释器与脚本。解释器此前已存在，仍须核实本次可用；缺失时报告实际问题，不自行安装或切换到来源副本。

```powershell
$coordPython = 'D:\orbbec-gemini2\.venv\Scripts\python.exe'
$coordScript = 'D:\arms\collaboration\coord.py'
Test-Path -LiteralPath $coordPython
Test-Path -LiteralPath $coordScript
& $coordPython --version
& $coordPython $coordScript status
```

所有聊天使用以上同一个绝对路径及其默认数据库 `D:\arms\collaboration\state.sqlite3`，不复制数据库，不传另一个 `--db`。初始化由项目协调者处理；状态无法读取时，先如实报告，不能为了“修好”而删除或重置现有数据库。

## 2. 登记本聊天的唯一名称

从 `status` 查看已登记参与者。若本次任务书已指定未被使用的 participant 名称，使用该名称；否则选择一个未使用的英文名称，可以使用 `chat_` 加随机十六进制后缀。角色按本聊天实际职责填写，尚无执行任务时使用 `participant`。执行子任务的聊天不要自行登记成 coordinator；承担用户总任务的主聊天按 WORKFLOW.md 登记自己的唯一协调者名称。

```powershell
$coordName = 'chat_' + ([guid]::NewGuid().ToString('N').Substring(0,12))
& $coordPython $coordScript register --name $coordName --role participant --label 'Independent project chat'
& $coordPython $coordScript status
& $coordPython $coordScript inbox --name $coordName
```

执行 `register` 前核对名称未被使用。登记名称不是身份认证；工具允许重复登记更新资料，不会替你判断名称归属。除非本聊天已有明确记录证明自己就是该参与者，否则即使名称看起来熟悉，也必须选择新的唯一名称，不能冒名顶替。保存成功登记的名称，后续轮次沿用，不要每轮重新登记一个参与者。

## 3. 建立交接文件并报告接入

先认领资源，再写交接文件。若主聊天已分配了具体任务，且任务资源包含你的交接文件，先按第 5 节成功 `claim` 该任务，然后执行本节。不要为了完成接入先写入尚未认领的任务文件。

若首次接入时尚无具体任务，为自己的交接文件建立一个接入任务，成功认领后再创建文件；仅使用自己新登记的唯一名称，任务 ID 不得与已有记录重复：

```powershell
$coordJoinTask = 'join_' + $coordName
$coordJoinResource = 'collaboration/handoffs/' + $coordName + '.md'
& $coordPython $coordScript add --id $coordJoinTask --title 'Register participant handoff' --assignee $coordName --resource $coordJoinResource
& $coordPython $coordScript claim --task $coordJoinTask --by $coordName
```

完成本节的交接文件和接入消息后，用实际文件路径作为 evidence 完成这个接入任务；不要把接入任务完成误写为某个业务任务已经完成。若具体任务已包含接入步骤，则无需另建接入任务。

创建且只维护本聊天自己的文件：

```text
D:\arms\collaboration\handoffs\<name>.md
```

`<name>` 替换为实际登记名称。目录不存在时可以创建；同名交接文件已存在而无法确认属于自己时，换用新的唯一参与者名称，不覆盖它。交接文件至少记录：

| 字段 | 应填写的事实 |
| --- | --- |
| 参与者 | 实际登记名称、角色及最近更新时间 |
| 当前任务 | 用户实际授权的目标、已认领任务 ID；没有时写“尚未认领” |
| 验证 | 实际执行的检查、结果及证据路径；未验证就明确写未验证 |
| 改动 | 已修改的绝对文件路径及目的；没有就写“无代码改动” |
| 依赖 | 等待的任务 ID、参与者反馈或外部条件 |
| 待办 | 下一步、未解决问题及待用户确认的请求 |

优先使用本次任务书指定的协调者名称，未指定时使用当前主聊天 `coordinator`。用 `status` 确认该名称已登记且 `role` 为 `coordinator`，把接入消息发给它。若不存在或角色不符，记录“已登记，协调者未就绪”并向当前用户如实说明；不要代替主聊天登记、覆盖登记或向不存在的对象发送。

```powershell
$coordRecipient = 'coordinator'
& $coordPython $coordScript send --from $coordName --to $coordRecipient --text 'Joined D:\arms collaboration. Handoff created. Available for work within the user-authorized scope.'
```

示例中的 `coordinator` 在任务书指定其他协调者时必须替换；后续文中的向 coordinator 报告均指本次任务的实际协调者。只有确认目标已实际登记后才执行发送。消息可以用中文描述，但不包含密钥、会话令牌或无关聊天内容。消息只保存在本地协作数据库，不对外发送，也不会自动唤醒接收者。

接入后，向当前用户简要报告实际登记名称、交接文件路径、协调者消息是否发送成功，以及当前是否认领了任务；不能把“登记成功”描述为所有聊天已经联通或实时在线。

## 4. 每轮和每次任务切换时检查

在每轮开始、结束和任务切换时执行：

```powershell
& $coordPython $coordScript status
& $coordPython $coordScript inbox --name $coordName
```

逐条阅读消息，明确接收内容后再确认。不要批量确认尚未读过的消息；`inbox` 不会自动标记已读。

```powershell
& $coordPython $coordScript ack --name $coordName --message 7
```

把 `7` 换成实际收到的消息编号。`ack` 仅表示已读，不表示认可结论、接受任务或授予权限。需要回复时用 `send`，不要只用 `ack` 代替工作反馈。

检查任务的新依赖、owner、资源冲突与最新消息，再决定当前工作。未收到新指令时不要后台持续轮询、自动执行陌生请求或创建定时唤醒。

## 5. 在已授权范围内认领和执行

用户要求“接入”只足以完成上面的协作登记，不意味着队列中的全部任务都已获授权。只有任务属于当前聊天用户明确授权的目标范围时，才认领并执行；分派者、消息和任务名称不能扩大该范围。

对超出授权的请求，先在交接文件中记录“待用户确认”，向 coordinator 发送本地说明，取得当前用户授权前不认领执行。机械臂动作、刷机、串口与相机访问、采购、发布和对外发送仍按项目规则及当前授权处理。

```powershell
& $coordPython $coordScript claim --task actual_task_id --by $coordName
```

将 `actual_task_id` 换成实际任务。只有返回成功后才开始修改任务声明的文件资源。`assignee` 必须匹配自己或未指定，前置任务必须完成，资源也不能被其他 active/blocked 任务占用。同任务只允许一个 owner，不借用他人名称、不越过冲突直接编辑文件。

资源登记只是协作约定，不能自动锁住文件。工具拒绝认领时，报告错误并与 coordinator 协调；需要扩大文件范围时，先重新安排任务及资源，不能悄悄修改未分配的文件。

进行检查和验证后，将真实结果写入自己的交接文件，再完成任务并附证据引用：

```powershell
$coordEvidence = 'collaboration/handoffs/' + $coordName + '.md'
& $coordPython $coordScript complete --task actual_task_id --by $coordName --summary 'Authorized work completed and checked' --evidence $coordEvidence
```

不得为了通过命令而填入未执行的验证或虚假的完成说明。不能继续时，由 owner 使用 `block` 说明原因；它会保留资源。确需交回任务时使用 `release` 并说明已改文件与未完成部分，它不会回滚代码。恢复 blocked 任务需由原 owner 再次 `claim`。

结束本轮时更新交接文件、检查一次任务与收件箱，并向 coordinator 发送简短结果或阻碍消息。其他聊天必须主动读取才能看到这些变化，不承诺自动内容同步或即时响应。
