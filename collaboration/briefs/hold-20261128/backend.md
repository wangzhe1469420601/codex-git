# Backend subtask

- Task: `hold-20261128-backend`
- Participant: `hold_backend_20261128` (register yourself, role independent-chat)
- Coordinator: `hold_coord_20261128`
- Expected title: 持续控制：会话与通信
- Workspace: D:\arms

Read AGENTS.md, collaboration/JOIN.md, and `D:\arms\collaboration\plans\hold-20261128.md` fully. Follow its exact HTTP/firmware contract. Register and claim before editing. Your resources within `outputs/robot_control/Arm-Studio-1.0/` are app.py, backend/, codex_bridge.py, tests/test_continuous*.py; also your own `collaboration/handoffs/hold_backend_20261128.md`. No static files, existing unrelated tests, or recursive chat creation.

Implement lease-based press control, prompt accepted response, nonqueued keepalive/stop, race-safe release-before-start, bounded serial worker, exact firmware 0.3.5 capability/identity validation, T530/T531/T532 and simulation. Keep old firmware discrete support and no idle hardware polling. Keep global stop/end/close safe; preserve torque, no implicit hold/rebase/retry. Version app as 1.0.5. Never expose/log control identifiers in evidence. Be mindful of operation/state locks and that existing POST helper waits for jobs; new start must return promptly with accepted, not a long-running job to poll.

Use fake links/clocks to test cancellation races, timeout, stale identifiers, multiple press arbitration, firmware failures, shutdown and old clients. Existing desktop suite has 101 tests. Do not run tests that open real hardware/camera or install/run the real 8766 service. Python: `D:\orbbec-gemini2\.venv\Scripts\python.exe`.

Send JOINED after register/claim, then progress/contract conflicts to coordinator via coord.py. Update your handoff, complete only with real evidence, and send final result. Hardware acceptance remains separate.
