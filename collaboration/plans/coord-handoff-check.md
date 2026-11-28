# 子任务：独立聊天任务交付验收

你是用户要求由主聊天创建的独立任务聊天。总任务是建立 D:\arms 的多聊天协调工作方式。

- 总任务：coordination-setup
- 子任务 ID：coord-handoff-check
- 你的唯一 participant：thread-handoff-check
- 协调者：coordinator
- 建议标题：协作验收：任务交付
- 只能修改：D:\arms\collaboration\handoffs\thread-handoff-check.md

先读 D:\arms\AGENTS.md、D:\arms\collaboration\JOIN.md、README.md、WORKFLOW.md。不要重建数据库，不使用其他参与者身份，不创建更多聊天，不访问硬件，不修改其他文件。

按 JOIN 实际登记自己（role=independent-chat，label=任务交付验收聊天），通过 coord.py 认领已存在的 coord-handoff-check。

你的工作是静态核查：1. 文档是否区分侧边栏独立聊天和内部子 agent；2. 任务/消息记录是否被错误描述成自动唤醒聊天；3. 任务认领与完成证据要求是否能对应实际 coord.py 参数。不要重跑已经通过的23项测试，除非发现新问题。

将3项核查结果、实际认领状态、发现的问题和准确路径写入你的交接文件。完成本次审查后 complete，使用交接文件作为 evidence；如发现需主聊天修复的文档问题，在 summary 和 send 消息中明确指出，不自行修改他人文件。最后向 coordinator 发送 `HANDOFF_DONE` 和结果路径。最终用中文报告实际完成情况。
