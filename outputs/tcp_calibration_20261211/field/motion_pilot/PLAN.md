# 独立短方案

范围：只写本目录；离线实现与回放，不枚举/打开串口、不启动相机，不提交或 push。父级执行提示词的实机许可不用于本次执行。

1. 固定现有 acquisition 与客户端来源哈希，复制不含设备构造的已验证函数。原 camera 子进程入口照用，避免 SDK 启动占串口线程 GIL。
2. 先用旧 validate_move 复现累计范围和重设起点漏洞；再实现文件计划、冻结批次原点、显式最多四段与动作账本。
3. 有界 transport 包装成熟 SerialTransport 与 UnifiedControlService：只开放 hello/status/begin/heartbeat/move_axis/end/release；每个执行调用一次 begin、一次 12/1 目标。取消优先；清理不受正常健康门禁阻挡。禁止 recover/home/feedback 修正入口。
4. 整批复用一次真实准备记录；默认 Ctrl+C/stop-file、反馈/故障/范围/8.5 秒 watchdog，实时视觉文件可选；前后采样丢板则失败，不宣称运动中视觉闭环，不逐段审批。直接调用 eb3fb2a 的 capture_stationary；板端 freshness 250 ms 与主机请求≤2秒区分，报告实际间隙，保留停稳0.5秒和窗口包含。记录原始目标、实际 ticks、RGBD 和板检测，保持 fk_verified=false。snapshot 的 synthetic 必须显式 bool。
5. 测试累计范围、冻结原点、取消竞争、异常清理、故障/身份门禁、零设备默认入口及采样窗口。交付主 agent 接口、可运行 CLI、离线日志。

执行入口只提供实现与 mock 回放，不在本聊天运行。当前已知 dev12 fault/stalled/event2 ID14，2137/2059/2029/2195/2663/2510，不可作健康起点；dev13 未刷写。健康恢复属于另一任务。

无子 agent 工具；本方案独立于父级主 agent 方案，复审为本聊天分阶段代码复审，不冒称外部独立审查。
