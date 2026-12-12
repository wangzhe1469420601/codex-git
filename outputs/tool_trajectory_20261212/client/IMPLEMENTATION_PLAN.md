# B5客户端独立简计划

日期：2026-12-11。已读worktree根implementation_plan.md，用户授权仅A/B离线实现，不访问硬件或改PID/死区/EEPROM；I0只是已观察参数，不当作已证实根因。

修改范围只限本client/及上级CLIENT_DELIVERY.md；分支fix/motion-error-20261211，不自行提交，不修改core/protocol固件或原工程。保留旧home()静态表路径，新增home_feedback()独立接口。主方统一dev12，等待主方最终capability、JSON key及策略ID合同；CORE_DELIVERY.md和home_feedback.hpp现有字段作为测试设计输入，不自行修改固件字段。

先编写并实际运行失败测试：HOME哈希/明确空爪许可门禁（0动作）、原/drive分离、六轴三新鲜到位、独立双肩、动态次数/逐轴offset/不变deadline/表身份、重复帧/故障/取消不重试；StopEvidence存在时，stationary但实际偏离stop_goal超过8不能报告stopped。CLI默认plan、显式home反馈与冻结HOME哈希确认，拒绝把历史HOME记录静默更新成当前身份。

契约到齐后修改Python协议严格校验HOME/stop遥测、新session op与独立等待路径；复用既有单owner、心跳退出、优先stop、输出预留与脱敏事件。HOME原六值与hash绑定，旧历史六值只保护/展示，不作为当前板端身份自动迁移；取消或失败后不自动recover/home/重试/纠偏。

新增真实候选C++ JSON CLI到Python服务的HOME/stop roundtrip，并保留原17项axis/停止/输出回归。仅在所有相称检查通过后更新来源hash、日志和交付；构建、版本、提交与实机由主方整合。
