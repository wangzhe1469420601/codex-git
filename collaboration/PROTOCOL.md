# 跨聊天协作工具约定

本文件是本地协调工具的接口约定。数据库与文件保存在 `D:\arms\collaboration`。这是一种共享任务与消息机制，不读取、合并或自动唤醒 Codex 的独立聊天。

## 数据与行为

- `coord.py` 仅使用 Python 标准库，默认数据库是脚本同目录的 `state.sqlite3`，支持全局参数 `--db PATH` 以便隔离测试。
- 所有 CLI 输出均为英文键名的 JSON；错误写 stderr 并返回非零退出码。输入中的任务说明和消息允许中文。不得访问网络、串口、相机或 Codex 聊天数据库。
- 参与者由唯一 `name`、`role`、`label` 登记。登记不等于在线，更不证明某个外部聊天已经接入；只有该聊天实际登记后才算接入。
- 任务状态为 `pending`、`active`、`blocked`、`done`。记录 assignee、owner、depends_on、resources、summary、evidence、更新时间。
- SQLite 事务串行化认领与状态变更。同一任务只允许一个 owner；任何前置任务未完成时不得认领。资源名称按相对项目路径规范化，忽略大小写并统一斜杠；同名路径或父子目录冲突。拒绝绝对路径、`.`、`..` 路径段和空资源名。资源登记是行为约定，不能阻止绕过工具的直接文件写入。
- 处于 active 或 blocked 的任务保留资源；没有过期自动抢占。仅 owner 可完成、阻塞或释放；释放回 pending，保留已有记录与说明，不回滚文件。blocked 可由原 owner 再次 claim 恢复为 active。
- add 只能依赖已经存在的任务；无编辑依赖接口，因此无法产生依赖环。assignee 若提供，必须为已登记的参与者，且仅该参与者可 claim。
- 完成任务要求非空 summary 和至少一项非空 evidence。evidence 是证据引用，不是工具自动验证过的结论。
- 消息收发者均须已登记；inbox 不自动标记已读，必须由接收者显式 ack。所有消息是本地记录，不对外发送。其他聊天需主动检查才会看到；工具不提供后台监听或自动执行。

## 命令

```text
python coord.py init
python coord.py register --name NAME --role ROLE --label LABEL
python coord.py add --id ID --title TITLE [--assignee NAME] [--depends-on ID ...] [--resource PATH ...]
python coord.py claim --task ID --by NAME
python coord.py block --task ID --by NAME --reason TEXT
python coord.py release --task ID --by NAME --note TEXT
python coord.py complete --task ID --by NAME --summary TEXT --evidence TEXT [--evidence TEXT ...]
python coord.py send --from NAME --to NAME --text TEXT
python coord.py inbox --name NAME [--all]
python coord.py ack --name NAME --message INTEGER
python coord.py status
```

`--depends-on` 与 `--resource` 均为可重复单值参数。`--db PATH` 放在子命令前。init/register 可重复执行，register 更新角色和显示名称。任务 ID 重复必须报错；不要覆盖旧任务。

## 验收范围

离线临时数据库测试必须覆盖：竞争认领只有一个成功、父子资源和大小写资源冲突、独立资源可并行、前置任务阻塞、只有 owner 可修改任务、blocked 保留资源、complete/release 释放资源、失败操作回滚、消息只由接收者确认、inbox 不隐式确认、拒绝非法路径、证据必填。CLI 必须在新临时目录完成一次两个参与者的完整协作演示。

本约定不授权任何机械臂动作、刷机、串口连接、采购或对外发送，也不修改已有硬件规则。
