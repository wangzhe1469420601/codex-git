# dev9手动控制独立复核

复核者 `home_compensation_review_20261210`，内部子 agent；任务 `manual-dev9-review-20261210`。仅修改本报告，不改实现，不访问串口或相机。

最终结论（2026-12-10，23:12:33 修正版）：本次独立复核通过，可以作为 dev9 手动控制程序交付。前次三个 GUI 阻断均已按当前文件复核解除，服务关闭线程问题与心跳失败显示也已修正。验证范围为离线服务/控制器测试和默认未连接窗口，不把本次结论写成用户已完成真实手动运动验收。

精简独立计划：

1. 对照服务方与主方方案，核对默认未连接、按住一次端点/松开停止与独立停止线程，以及排队动作在实际 I/O 预检后的 stop epoch 再检查。
2. 核对绝对目标合法性、互斥与原目标验收，HOME 与停止共用一个串口、可被打断且区分原保存目标/板端 command，关闭时心跳退出和串口释放。
3. 核对界面 release/移出/失焦/Space/Escape/close 的停止路径与错误显示，复用已通过的针对性测试证据；存在具体缺陷立即交主方或服务方修复，最终再给可交付结论。

当前阶段：已读主方计划、已认领，等待服务方方案和最终代码。P1 实验暂停；此前两个 P1 独立聊天尚未创建，本次为内部子 agent 复核，不作独立聊天创建声明。

开发中发现，待修正后复核（15:00 UTC 静态快照）：

- checked_service 没有传入已经配置的 HOME 表 ID/hash，服务 home 的配置检查会拒绝真实 HOME。
- 心跳 failure 仅在 fill_targets 检查，常规 poll 未传播失败，空闲心跳出错后 phase 仍 ready。
- connect 前关闭旧实例异常仍显示“已关闭”并丢掉实例；disconnect 也无条件置空/idle，不能如实保留尚未关闭的串口状态。
- service close 在 join 超时且线程仍存活时仍继续 transport.close，与先结束心跳再关串口的要求不符。
- HOME 循环被 stop 中断后，GUI 直接 close，而优先 stop 可能还在采三帧静止反馈；需要串行安排关闭，避免先关串口再验证停止。

上述问题分别经 coord 消息 378、380、382 交服务方/主方。当前尚不作可交付结论。

服务方案已互审同意（消息 381）：单一 transport，stop 不等待 operation 锁；dispatch 在 I/O 预检后再次检查停止代次；HOME 先结束手动 lease 并 join 心跳，再发一次原 HOME，验证 board_auto/home_auto 实际 command 与原目标；恢复先读匹配 fault_event 证据。15:02 已静态确认 close 的心跳存活分支修为保留 opened，记录 close_failed/port_closed=false，未继续关闭 transport；相应失败复现测试已经加入，待最终测试结果。GUI 其余问题尚待修正版本。

服务方最终针对性结果（coord 385）：43 项及 20 个 subtests 通过，覆盖 press/axis/pose I/O 预检中停止后不 dispatch、HOME end→home 切换停止后不发 HOME、另一线程取消 HOME、持位目标寄存器、原目标 ±8、停止锚点漂移、心跳退出后 close、fault_event 读取后恢复一次。已读相关代码和失败复现测试，服务实现未见阻断，不重复运行。GUI 仍等待最终修正版，整体可交付结论待后补。

GUI 23:05:43 版本复核：常规 poll 已加入心跳 failure 传播，此项修正；默认未连接窗口的既有 `reports/gui-smoke.json` 为 passed，serial_factory_calls=0、运动按钮禁用、未连接停止不访问设备、关闭退出。三个阻断仍存在：checked_service 未传 HOME 表身份；关闭旧实例失败时仍丢实例/假显示释放；HOME 被优先 stop 打断后仍在普通 worker 立即 close，没有等待 stop 完成三帧验停。当前 6 个控制器测试的 FakeService.stop 立即完成，尚不能覆盖最后这个并发窗口。需主方修正这三项并提供相应针对性验证后，才可给出整体通过结论。

上述段落保留开发中快照，最终以 23:12:33 修正版为准；三个阻断已解除：

1. `checked_service` 现明确传 `CONFIG['home_table_id']` 和 `CONFIG['home_table_hash']`，与服务构造接口一致，HOME 不再因缺配置而必然拒绝。
2. connect 关闭旧会话若异常且 `_opened` 仍 true，则保留原 owner、报错并拒绝创建新实例；异常清理只处理本次实际创建的实例。disconnect 关闭后若 `_opened` 仍 true，同样保留服务和 fault 状态，记录“串口尚未释放”，不发 closed/disconnected 成功事件。只有实际关闭后才清空 owner。
3. HOME worker 返回后仅把收尾提交到同一个 priority 队列；已在执行的 stop 三帧验停先完成，之后才 close。若 disconnect 已开始，HOME worker 不另抢收尾，由 disconnect 先 stop、等待活动任务退出、再 close。关闭失败路径保留真实状态和记录。

主方先为第 2、3 项新增失败测试，在旧实现得到 2 FAIL，修正后 `tests/test_manual_controller.py` 为 8/8 通过。本方已读两个新增测试和相关当前实现：一个使 close 抛出且保持 opened，核对原 owner/fault 保留；另一个用 gate 延迟 stop 验证完成，核对 HOME worker 返回时串口仍打开、且 stop_verified 排在 close 之前。这覆盖此前即时 FakeService.stop 无法暴露的窗口。复用该针对性结果和服务方 43 项+20 subtests，不重复执行。

当前交互边界已读：默认构造不调用串口工厂，扫描只读系统端口元数据；用户确认后连接。按下只发一次端点，release/移出、失焦、Space/Escape 走优先 stop；排队 controller token 和服务 I/O 预检后 stop generation 共同取消迟到动作。目标 tick 使用实时限位并联动肩从轴，拒绝非法整数/范围/接触锁；到位按原目标 ±8 验收，实际 drive 从板端反馈读取。HOME 同一 transport 结束 lease、退出心跳、只发一次原 HOME，区分保存点和补偿 command，三帧到位加 2 秒保持，能够中断。snapshot 为本地脱敏副本，无额外后台串口轮询；关闭先结束心跳和停止验证，再释放串口。没有自动重试动作或自动 HOME。

最终交付证据为本报告、`control/SERVICE_DELIVERY.md`、当前 `tests/test_manual_controller.py` 和 `reports/gui-smoke.json`。启动器/README/快捷方式和用户现场操作由主方交付；本复核没有代替用户按任何运动键，也没有新建此前尚未创建的两个 P1 独立聊天。
