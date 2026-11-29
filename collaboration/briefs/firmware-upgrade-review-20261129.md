# 升级工具只读审查

- 总任务 firmware-upgrade-tool-20261129；子任务 firmware-upgrade-review-20261129。
- 执行者 upgrade_review_20261129，内部子 agent；协调者 hold_coord_20261128。
- 工作区 D:/arms。先读 AGENTS.md、collaboration/JOIN.md 和本轮 plan，登记并认领自己的任务。
- 先检查 outputs/firmware/servo-console-0.3.15/host/deploy_manual_range.py、work/robot_control/usb-deployment-0.3.15/verify_written_image.py，列出统一工具必须保留的边界。主聊天随后提供新工具完成通知。
- 新工具位于 releases/firmware_upgrade。重点检查：默认离线；身份/完整旧闪存/断12V；一次写入；核验失败不复位；补验绝不写/擦除；重复运行、部分写入、中断状态和版本错配；错误记录/脱敏/私有备份；成功与现场验收分开。
- 不访问设备、不复位、不刷写，不改生产或工具文件。仅允许修改 collaboration/handoffs/upgrade_review_20261129.md。可以运行离线测试。
- 报告具体缺陷及建议；结束按项目流程 complete 并向协调者发送本地消息。
