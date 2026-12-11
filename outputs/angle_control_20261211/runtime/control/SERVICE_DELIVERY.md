# dev9手动控制服务交付

执行者 `board_compensation_client_20261210`，内部子 agent。任务 `manual-dev9-service-20261210`。修改仅 `control/service.py`、本报告、指定service测试及新 `tests/control/test_manual_service.py`；未修改vendor、root配置、UI或启动入口，未打开串口/操作硬件。

精简独立方案已通过coord374/375给主方：保留原单串口/心跳/press-release框架；目标和HOME只传原目标、读主板实际命令；新增本地snapshot与不等operation锁的stop；所有目标发送前按停止epoch复核；HOME在原实例内结束lease、退出心跳、单次home及可打断验收。复核方377/381/384已互审并确认实现方向及close问题修复。

## UI接口

```python
service = UnifiedControlService(
    transport,
    expected_home_table_id=config_home_table_id,
    expected_home_table_hash=config_home_table_hash,
)
service.open()  # hello/status only, no motion or lease
service.snapshot()  # local redacted deep copy; no serial transaction or I/O wait
service.begin(workspace_clear=True, physical_stop_ready=True)

# Send original ticks. Do not pass compensation_ticks, including zero.
service.move_axis("base", 1907)
service.move_pose([1907, 2040, 2056, 2140, 2567, 2514])
service.press("base", 1)  # exactly one endpoint command; independent keepalive
service.release()  # stop/hold, retain lease

# Call from a separate priority thread, not the long-running worker queue.
service.stop()

# Same transport instance, no second serial opening or opaque HOME executable.
service.home(workspace_clear=True, physical_stop_ready=True)

# Join/wait for any in-progress stop verification before closing in the UI.
service.close()
```

`snapshot()`返回最新status的脱敏深副本；未有反馈时为None。它不轮询、不开新心跳线程、不等待串口I/O锁。UI应从本地副本更新显示，不能用定时status轮询替代。

`stop()`返回 `status=stopped/not_connected` 等结果。`move_axis/move_pose/home` 被打断时返回 `status=interrupted`；预检期间先发生停止时返回 `cancelled_before_dispatch`，不锁存设备故障。UI必须等独立stop线程完成停止验证后再close；HOME worker收到interrupted可能早于stop线程完成三帧验停。

## 目标、补偿与停止

- 只接受固件 `2.0.0-rc.9-dev.9`。普通动作只发原move_axis/move_pose目标；任何显式 `compensation_ticks`（含0）均拒绝。实际drive、offset、matched IDs和表身份来自主板 `board_compensation`。
- 记录原目标与实际drive目标。核对主板requested mask/目标、自动来源、非活动轴无补偿、command位于实时限位；运动期间完整selection不得变化，两套主板表身份不得变化。普通pose肩对仍为4096，HOME独立。
- 每个新鲜到位帧都检查原目标±8，必须连续3帧quiet/reached/manual，不能用前两帧错误而最后一帧正确制造通过。pose包含全部六轴验收；被动轴仍沿用原板端漂移合同。目标完成不会自动HOME。
- 各动作入口捕获 `_stop_generation`；I/O预检后、真正发目标前在独立状态锁中再核对。stop/release先递增epoch并设置interrupt，再争I/O锁，避免排队press或目标在STOP之后迟到。清除interrupt和实际dispatch在同一状态锁内，不会抹掉新停止意图。
- stop不获取 `_operation` 锁：HOME使用一次cancel，手动lease使用release，空闲状态只读反馈。一次HOME取消有锁存，不重发HOME或自动重复取消。
- 停止检查保留扭矩、健康反馈和lease语义，要求3个新鲜静止帧，并增加停止锚点±8tick位置保持核验，不能只靠stationary标志报告已停。不会发送T=0或自动回原点。

## HOME

构造时必须绑定config的独立HOME表ID/hash，HOME时明确现场准备。先在同transport内结束已有手动lease，再设置心跳退出并join，之后一次原 `home+confirm/workspace_clear/physical_stop_ready`。没有第二串口、主机offset或速度覆盖。

要求能力 `board_measured_home_compensation`、绑定表身份、`home_auto`、六个相同非空规则ID（含0offset）、mask63以及requested_targets等于保存原HOME `[2040,2040,2049,2140,2567,2514]`。HOME肩部offset独立，不强迫反号或和4096；保存HOME/hash由原vendor协议保持。

六个实际goal寄存器必须来自新鲜反馈并等于主板command_targets。实际位置始终按保存原HOME±8验收：3个全六轴时间戳均向前的到位帧，再2秒连续静止/ready保持，全程核对goal、selection、目标写+1、hold写不增及无lease。未命中、错误goal、保持漂移或健康变化都失败。成功没有额外hold/end写；返回后串口仍在原实例内，主方可close后把UI标记未连接。

HOME未完成时独立stop线程可立即设置interrupt并在下一次有界I/O机会发送cancel；HOME观察循环返回interrupted，停止线程继续严格验停。失败不会自动恢复或重试HOME。

## 显式恢复与关闭

recover仍要求调用方传当前已检查的 `expected_fault_event_id` 和两项现场确认。发送recover前先读取相同ID的 `fault_event`、记录证据，再读status核对当前故障仍相同、可恢复、静止、无lease；只执行一次recover，既有动作失败仍要求关闭/检查后再开始新的明确会话，不自动清故障。

close先结束会话、设置心跳退出并join。若心跳仍alive，报告 `heartbeat_thread_did_not_stop` 和 `close_failed/port_closed=false`，保留opened，避免线程仍在使用串口时关闭并假称已释放；线程退出后可由调用方再次关闭。正常路径在I/O锁内关串口，并记录真实port_closed及stop_verified。

## 验证

先新增8个失败测试，复现旧service没有snapshot/HOME/stop、主机offset未拒绝、前两帧错误仍到位、预检STOP后仍发press等问题。另根据独立复核增加并先复现2项失败：heartbeat仍alive时旧close会关transport；位置漂移9tick但stationary=true时旧stop仍报告成功。相关问题均已修复。

最终运行：

```text
python -B -m pytest tests/control/test_manual_service.py tests/control/test_service.py tests/control/test_transport.py -q
43 passed, 20 subtests passed in 10.64s
```

新增测试还覆盖axis/pose预检停止、HOME切换中停止阻止dispatch、另一线程HOME取消、HOME保持期实际goal复核、故障事件先读后恢复和正常补偿目标。原service假板已同步dev9主板schema；原主机offset测试改为读取主板自动offset。transport的4项既有检查通过，vendor未改。

使用现有 `D:/arm-rebuild-20261129/.venv/Scripts/python.exe`，未安装依赖。旧 `test_entrypoint.py` 要求不存在的dev6 arm_control.py入口，本隔离包不适用，未复制旧入口或为其改新程序。实际GUI、启动脚本、最终打包和现场手动验收由主方负责。
