# 子任务：独立聊天接入与双向消息验收

你是用户要求由主聊天创建的独立任务聊天。本次总任务是建立 D:\arms 的多聊天协调工作方式。

- 总任务：coordination-setup
- 子任务 ID：coord-connect-check
- 你的唯一 participant：thread-connect-check
- 协调者：coordinator
- 建议标题：协作验收：消息接入
- 只能修改：D:\arms\collaboration\handoffs\thread-connect-check.md

先读 D:\arms\AGENTS.md、D:\arms\collaboration\JOIN.md 和 README.md。不要重建数据库，不要使用其他参与者身份，不创建更多聊天，不访问硬件。

按 JOIN 的命令实际登记自己（role=independent-chat，label=消息接入验收聊天），通过 coord.py 认领已存在的 coord-connect-check。读取 inbox，然后向 coordinator 发送 `CONNECT_READY: independent chat registered; waiting for coordinator acknowledgement.`。

主聊天会向你的本地 inbox 返回包含 `CONNECT_ACK` 的消息。你可在当前任务内间隔 10–20 秒检查 inbox，总等待不超过 3 分钟，不创建自动任务、不设置后台轮询。收到后显式 ack，并在交接文件记录自己如何登记、认领、发送、接收及确认，注明观察到的消息 ID 与实际路径。

收到主聊天回应后 complete，使用该交接文件作为 evidence，再 send 向 coordinator 发送 `CONNECT_DONE` 和结果路径。若等待后仍无回应，block 并报告实际阻塞，不伪造 ACK。最终用中文报告实际完成情况。
