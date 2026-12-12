# 定时轨迹固件与服务独立离线审查

审查日期：2026-12-12，Asia/Shanghai。协调参与者：`trajectory_review_20261212`；接收方：`tcp_01a26545`。

结论：审查中发现并复现的预填充偏移缺口、客户端过期采样校验缺口，均已由实施方修复，并通过独立回归。同毫秒采样比较的边界问题也已修复。当前独立测试为 **7/7 通过，附加同毫秒诊断 1/1 通过**。对当前应用至少 100 ms 的路径点间隔，没有剩余的已确认阻断缺陷；通用服务仍存在密集点流吞吐限制，以及一处启动延时范围的文档/编码器差异，见下文。

本报告仅评价离线源码与测试结果，不是实机验收或部署批准。未连接设备、打开真实串口、刷机、提交或推送；未修改实现。只新增本报告和 `review_tests/` 下三份测试源码。主协调方处理整合和版本管理。本轮不重复处理 Maxwell 已负责的首次 `trajectory=null` 和初始肩部求和问题。

审查读取了 PLAN、TRAJECTORY_WIRE，以及 timed_trajectory、controller、protocol、main 调度、follow_trajectory、输入队列和 SerialTransport。采用 stop-that-shit review 范围约束。生产源码由其他执行者并行修改，因此下列失败与通过必须按先后状态理解。

**已关闭：P1，预填充期间位置偏移后仍可能写回旧起点。**

原 `monitorTrajectory()` 在 `!trajectory.written` 时提前返回，`trajectoryHealthy()` 只检查一般健康、租约和时序。服务采用 2000 ms 启动延时；在这段时间内，夹爪偏移 21 tick 或其他轴偏移 65 tick，只要反馈健康且未越机械限位，轨迹仍保持 active。t0 的第一次写入会使用保存的 initial_targets，之后才有机会在反馈监控中发现偏移。这与固定夹爪和从实际起点开始的约束不符。

生产控制器头文件回归最初失败：`prefill_gripper_drift`、`prefill_arm_drift` 均未触发故障。消息 535 提前报告，537 提交复现证据。实施方随后在 `Controller::trajectoryHealthy()` 首次写入前增加六轴相对 initial_targets 的 2 tick 偏移检查，错误为 `trajectory_start_drift`。因为反馈、tick、heartbeat 和 append 都调用该检查，修复覆盖了多个时序入口。复测两例均通过，且 `target_writes` 增量为 0；安全保持写入属于原停止语义，不能与轨迹目标写入混淆。消息 542 已通知复测结果。

**已关闭：P2，汇总新鲜度字段掩盖过期的单舵机采样。**

原 `validate_status()` 仅检查 board_time_ms、feedback_number 的类型，服务 `_health()` 只检查 sample.at_ms 的整数范围。对真实原生固件生成的 compact delta，将一轴 at_ms 改成 board_time_ms−1000，保留 feedback_valid=true、feedback_age_ms=0，生产 `decode_trajectory_reply()` 仍接受该矛盾消息。不是仅用替代 API 推演：测试先完成 SerialTransport → 原生固件 JSON → 生产解码器 → 实际服务的 80 点路径，再对捕获消息做单字段变异。

回归 `test_stale_sample_cannot_be_accepted_as_live_delta` 最初失败，异常 `ProtocolError` 未抛出；消息 540 已立即报告。实施方已在持有租约或定时轨迹 active 时，对每轴执行 uint32 时间校验及 `(board_time_ms - at_ms) % 2**32 <= 250` 检查，过期或未来时间均拒绝。独立复测通过。本结论证明客户端能拒绝该矛盾状态，不意味着先前已在真实板上观测到伪造或过期消息。

**已关闭：P3，同毫秒旧采样被误当成写后目标寄存器证据。**

原目标寄存器检查使用 unsigned 差值 `< 0x80000000`，包含相等时间。若采样在写入前捕获，写入后才投递，且两者落在同一毫秒，则旧 goal_position 会误触发 `goal_acceptance_failed`。独立诊断最初失败。

生产 main.cpp 当前先完整采样并调用 feedback，再调用 tick；下一次采样至少间隔 50 ms。因此本审查没有将这种反向投递顺序认定为当前主循环可达的实机缺陷。实施方仍按精确边界修正为 `static_cast<int32_t>(sample.at - trajectory.last_write_ms) > 0`。独立 `--same-ms-diagnostic` 现已通过；端点验收本身也使用严格晚于 endpoint_written_ms 的反馈。

**剩余限制：持续 20 ms 路径点流在 115200 波特率下不可持续。**

服务允许严格递增的时间点，没有最小点间隔。32 点缓冲最多覆盖 640 ms 的 20 ms 点流；每次最多补 8 点只补充 160 ms。已存在的原生联调记录 compact reply 最大约 2709 byte，仅响应线路时间就约 235 ms（115200，8N1），还未计入 append 命令和服务显式 heartbeat。扩大启动延时或预填满 32 点只能延后欠载，无法补足长期吞吐。

独立测试用合法的固定位置、20 ms 间隔、200 点输入复现了 `trajectory_underflow`，停止后轨迹 inactive、扭矩保持开启。最终观测 last_point_seq=32；故障清理后的 elapsed_ms=1720，这不是欠载发生的精确时刻。该次序列最大命令 705 byte，最大完整响应 4940 byte。相同生产链路的 100 ms、80 点输入完成。

当前应用 `app/tool_trajectory.py::timed_points()` 已采用 `max(100, ceil(displacement*1000/speed))`，所以本限制不阻断当前应用。建议在 follow_trajectory 的公共接口说明中明确线路预算和可持续供给要求；若需要支持更密集的外部路径，应在发送前合并等价线性点或设计明确的重采样，不能宣称固件 20 ms 插值更新等于主机可持续发送 20 ms 路径点。现有欠载故障处理有效，不应取消此保护。

**剩余轻微差异：start_delay_ms 的编码器范围与固件约定不一致。**

TRAJECTORY_WIRE 和固件允许 300–2000 ms，Python `validate_trajectory_command()` 则要求 1000–2000 ms。合法的 300–999 ms 低层请求会在主机发送前被拒绝。当前 follow_trajectory 固定使用 2000 ms，因此不影响应用。精确建议：若保持 wire v1 的低层合同，将 Python 参数表中的 `("start_delay_ms", 1000, 2000)` 改为 `("start_delay_ms", 300, 2000)`；继续保留服务自己的 2000 ms 策略。若此差异是有意的线路策略，应在文档明确主机子集。本审查未修改实现。

其余重点的结论与证据如下：

| 项目 | 结论及实际边界 |
| --- | --- |
| millis 回绕与预填充 | started 使用带符号时间差，time 在启动前为 0，remaining 的无符号差在最大 2000 ms 前视范围内成立；120000 ms 运行界限远小于半个 uint32 周期。读取了既有 wrap_clock 回归，未发现新增回绕缺陷。 |
| 32 点队列、8 点批次 | append 在 push 前完整验证序号、时间、限位、速率、肩部互补和固定夹爪；容量先检查，批内拒绝不部分入队。健康失败可触发停止清空队列，这是安全动作，不是接受了部分无效批次。 |
| 20 ms 名义更新、200 ms 超时 | tick 跳到当前时间的插值目标，最多发一次，不追赶补发旧目标。反馈采样阻塞使 20 ms 不能视为硬实时保证；反馈/心跳/追加命令均可能先触发时序保护。独立测试覆盖 heartbeat 和 append 直接遇到租约过期、201 ms 调度间隙、缓冲尾时间的六种组合。 |
| press/pose/axis 互斥 | 轨迹从 buffering 到 settling 一直保留非零 motion_mask。独立测试在三个阶段逐一调用 press、movePose、moveAxis，全部拒绝且没有额外目标写入。 |
| 取消、release、lease | stop 清 active 和 count；暂停观察不运行轨迹更新。独立测试三个阶段 release 后继续 tick/heartbeat，再发旧 append/旧 id begin，均未恢复。既有持扭矩、安全保持和完成目标保持语义延续，没有引入 HOME 或 torque-off。 |
| t0 及双肩实际偏差 | 固件 initial_targets 来自实际反馈，第一段逐轴插值至互补路点，不在 t0 强制肩部规范化。读取 measured_start_no_jump 和服务实际起点校验；Maxwell 的相关修复不在本审查重复补测范围。 |
| 固定夹爪 | 后续每点目标必须等于实际 initial_targets[5]；首段夹爪增量为零。运行期有 20 tick 偏差检查，预填充偏移现已在首次写入前拒绝。 |
| 实测端点 | 最终点写入后进入 settling；需健康、到位、目标寄存器一致、严格写后采样及三个独立静止帧，2500 ms 超时。服务另需三个更新采样且实际终点误差不超过 8 tick；不是时间走完即成功。 |
| 协议合并 | compact delta 限定动态键、会话和 fault_event 身份，去掉旧 terminal/visual 状态后重新校验；故障、停止和完成返回完整状态。首次 trajectory=null 的实现修复由 Maxwell 负责。 |
| 线路大小 | 编码器限制命令 1024 byte；已有 native metrics 记录 713 / 2709 / 4330 byte（命令/compact/full），本次欠载故障清理最大 full 为 4940 byte，仍小于 5700 byte 预算。此为已测场景，不是所有历史故障组合的穷举上界。 |
| 实际串口时序验证范围 | NativeSerial 替换串口为子进程管道，运行真实生产协议、编码器、解码器和服务，并按 115200 线路字节数推进板时钟；舵机植物为理想模型，未运行 ESP32 main.cpp 的实际 UART/采样调度。故不声称证明了真实 20 ms 更新、0.75 s 超时裕量或实机精度。 |

本轮自有交付文件：

- `reports/independent-trajectory-review.md`
- `review_tests/test_review_controller.cpp`：生产头文件回归；复用既有离线 fixture，不复制控制器算法。
- `review_tests/test_review_transport.py`：编译真实 native protocol_cli，使用生产 SerialTransport/codec/service；临时二进制在测试结束后清理。
- `review_tests/run_review.py`：统一离线入口，不连接设备，不生成持久构建产物。

在本候选根目录执行：

```powershell
& '.venv\Scripts\python.exe' -B review_tests/run_review.py
& '.venv\Scripts\python.exe' -B review_tests/run_review.py --same-ms-diagnostic
```

第一次命令最终退出码 0：5 项控制器用例通过，2 项协议/服务用例通过。第二次最终退出码 0：1 项同毫秒诊断通过。C++ 使用 `g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2`。之前出现的失败已明确报告并用于驱动修复，未以最终成功覆盖其存在。

审查后段读取的实现指纹如下。源码仍由主任务并行整合；这些指纹用于辨认审查快照，不表示后续变化自动获准。

| 文件 | SHA256 |
| --- | --- |
| firmware/include/timed_trajectory.hpp | bdca27d11c6c9c3ff0b6645bf396e9c9d180df25ac8093b44fbf805d5f8dfb80 |
| firmware/include/controller.hpp | f373917a25a9161cbeee04eea0df627b69b431ed9ee55d34ed212e38667fb4a0 |
| firmware/include/protocol.hpp | a9fc67922864d0a3f9d29e78c5421579f4de37b2f46271ca08700f6326512319 |
| firmware/src/main.cpp | c471172c776b7cf521df38e50d45a857ca05bade5e5fa49a65f746cf9f7cf518 |
| client/control/service.py | 32a866a1b3c36316c1f6b9dbb5eb15e9242395a6da8e8b2925eb4e90f29a37d0 |
| client/arm_absolute_client/protocol.py | 804bb68db570330a1f58d578c88d4b2bd3cafde96f1a45b04995fc57797df274 |
| client/arm_absolute_client/transport.py | 91153b29c0f07f86b0fc917d9247224ea1dab9491aa9e1d6ed704dcf59e6b11a |

协调消息 535、537、540、542、546 已实际保存到共享数据库。保存消息不代表主协调方已经阅读；最终交付另行发送报告路径。

## 主任务最终修订

启动延时范围差异已修复：生产编码器与固件同为300–2000ms，服务仍固定2000ms。新增边界回归先复现300ms拒绝，再修复通过；完整客户端58项通过。原20ms主机点流吞吐限制仍保留，应用使用至少100ms航点间隔。
