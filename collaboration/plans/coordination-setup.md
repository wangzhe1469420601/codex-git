# 多聊天协调接入验收计划

总任务：把“主聊天提出计划、创建独立聊天、按任务分工、接收成果并验收”落实到当前项目。

协调者：当前“子agent布置”聊天，participant 为 coordinator。

底座：coord.py 与文档已实现；23 项独立 CLI 测试通过。内部子 agent 已完成实现、测试和文档，它们不计作独立新聊天。

本次需要创建两个项目内独立聊天，分别承担互不覆盖的部分：

| 子任务 | 指定 participant | 分工 | 允许修改 |
| --- | --- | --- | --- |
| coord-connect-check | thread-connect-check | 验证实际聊天接入、主聊天与任务聊天双向消息及确认 | handoffs/thread-connect-check.md |
| coord-handoff-check | thread-handoff-check | 验证实际任务认领、交付证据与完成报告，并审查接入说明 | handoffs/thread-handoff-check.md |

两项可并行。它们只核查协调机制，不修改机械臂程序，不访问硬件，不开启更多任务聊天。

验收：两项登记由相应独立聊天自行执行；主聊天观察实际界面提交，并从正式共享数据库收到结果。若其中一项未运行或被阻塞，如实记录，不用子 agent 冒名完成。

最终结果记录到 evidence/coordination-setup.md。后续总任务使用独立计划文件和任务书，不复用本次验收任务 ID。
