# 机械臂控制工作区

此目录承接“机械臂控制”聊天的资料和相关项目，后续可以直接在当前聊天继续。

- [接续说明](接续说明.md)：需求、当前程序、最后的故障和下一步。
- [原聊天完整可见对话](migration/完整对话.md)：已恢复的用户消息、助手答复、进度和图片。
- [新版程序使用说明](outputs/robot_control/Arm-Studio-1.0/README.md)。
- [迁入验证](migration/迁入验证.md)：文件校验和迁入后的离线验证。
- [文件清单](migration/file-manifest.json)：每个源路径、新路径、文件大小及 SHA-256。

程序入口：`outputs/robot_control/Arm-Studio-1.0/启动机械臂空间控制台.cmd`。本次迁入没有启动设备或恢复旧控制会话。

`references/calibration_project` 保存旧控制与固件项目；`references/planning_project` 保存方案、CAD、图纸和采购资料；`migration/source-project-config` 保存原角色配置和背景。原文档中的绝对路径是历史路径，优先使用上方新入口。

资料已复制到当前工作区；原聊天的消息没有合并到当前聊天的界面时间线，原文件保留。

多聊天协作入口：[协作说明](collaboration/README.md)、[总任务拆分与调度流程](collaboration/WORKFLOW.md)、[已有聊天接入说明](collaboration/JOIN.md)。主聊天先规划，再为不同子任务建立任务聊天，通过共享任务状态和交接记录汇总成果；是否成功启动以实际提交和接入记录为准。
