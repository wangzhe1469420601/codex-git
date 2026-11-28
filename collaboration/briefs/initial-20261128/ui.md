# Wide manual UI and saved initial pose

- Parent: initial-20261128
- Task: initial-20261128-ui
- Suggested title: 大范围手动控制：界面与初始位置
- Participant: initial_ui_20261128 (new independent chat)
- Coordinator: hold_coord_20261128
- Workspace: D:\arms

Read AGENTS.md, 接续说明.md, collaboration/JOIN.md, then `collaboration/plans/initial-20261128.md` fully. Implement its fixed UI/HTTP contract using existing UI style. User requires all five joints large-range press/hold, release stops. Gripper uses factory angle convention and OPEN/CLOSE endpoints; buttons show张开/闭合. Preserve old hold-control cancellation guards.

Own static/, tests/check_initial_ui.mjs, tests/serve_initial_fixture.py, evidence/initial-ui/ and own handoff. No backend/app.py, existing tests, firmware, root docs, dist or installed app edits. Add explicit wide-mode review/enable/disable and all five effective ranges, pure-save initial-position controls, actual angles and90 target deviations with unchecked accept_actual override, saved timestamp/mode. UI must show valid displayed factory gripper values even near186.855 close endpoint. Disabled while holding/stopping/busy, forbid discrete/path while wide. No auto-open/close click, automatic motion or stale press resurrection. Handle old backend/no new status and old firmware honestly.

Use an isolated fake backend/browser with actual pointer/key events. Verify five axes >small-envelope display, enable/disable errors and lost replies, release/blur/hidden/Escape, saved data load/failure/actual override, simulation/hardware separation, no save or enable from stale pressed state. Record browser errors/screenshots, avoid hardware. Register and claim task, send JOINED, maintain handoff/check+ack inbox; complete with evidence and send results. No recursive chats/subagents. Never operate production hardware app or open serial/camera. Python D:\orbbec-gemini2\.venv\Scripts\python.exe; Node/Chrome available.
